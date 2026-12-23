'use strict'
const $ = id => document.getElementById(id)
const node = (tag, text, css) => {
  const el = document.createElement(tag)
  if (text !== undefined) el.textContent = text
  if (css) el.className = css
  return el
}
const set = (id, text) => { $(id).textContent = text ?? '—' }
const access = location.hash.slice(1) || sessionStorage.getItem('access')
if (location.hash) {
  sessionStorage.setItem('access', access)
  history.replaceState(null, '', location.pathname)
}
const names = {robodojo:'RoboDojo', robocoliseum:'RoboColiseum S2', urai:'PiPER · URAI', franka:'Franka FR3'}
const cameraNames = {head:'主视角', left_wrist:'左腕', right_wrist:'右腕', wrist:'腕部', external:'外部', left:'左侧', right:'右侧', front:'正面', gaze:'主视角'}
const active = r => ['running','recording','stopping'].includes(r?.state)
const pad = n => String(n).padStart(2,'0')
const clock = s => s == null ? '—' : [s >= 3600 ? pad(Math.floor(s/3600)) : '',pad(Math.floor(s/60)%60),pad(Math.floor(s)%60)].filter(Boolean).join(':')
const pretty = x => (x || '').replaceAll('_',' ')
const scene = r => [r.part, r.seed != null ? 'Seed '+r.seed : '', r.layout != null ?
  (r.bench === 'robocoliseum' ? 'Instance ' : 'Layout ')+r.layout : ''].filter(Boolean).join(' · ')
let config, runs = [], platform = 'robodojo', current = '', data, slot = 0, camera = '', moving, follow = true
let loading = false, busy = false, pending = null, frameList = [], requestId = 0

async function api(path, body, image=false) {
  const headers = {Authorization:'Bearer '+access}
  const options = {headers}
  if (body) {
    headers['Content-Type'] = 'application/json'
    options.method = 'POST'
    options.body = JSON.stringify(body)
  }
  const response = await fetch('/api/'+path, options)
  if (!response.ok) throw new Error((await response.json()).error || '请求失败')
  return image ? response.blob() : response.json()
}
function warning(text) {
  set('notice',text || '')
  $('notice').hidden = !text
}
function status(r) {
  if (r.state === 'unconfirmed') return ['请现场确认停机','bad']
  if (r.state === 'failed') return ['运行出错','bad']
  if (r.state === 'stopping') return ['正在停止','']
  if (r.state === 'stopped') return ['已停止','']
  if (r.state === 'incomplete') return ['记录不完整','']
  if (active(r)) return [r.owned ? '运行中' : '记录中','active']
  if (r.valid === false) return ['未计分','']
  if (r.success == null) return ['已结束 · 未判分','']
  return r.success ? ['成功','good'] : ['未成功','bad']
}
function options(el, values, label=String) {
  el.replaceChildren(...values.map(v => new Option(label(v),v)))
}
function bench() { return platform === 'real' ? $('robot').value : platform }
function choosePlatform(name) {
  platform = name
  for (const b of $('platform').children) {
    b.classList.toggle('chosen',b.dataset.value === name)
    b.setAttribute('aria-pressed',b.dataset.value === name)
  }
  $('hardware').hidden = name !== 'real'
  $('simulation').hidden = name === 'real'
  if (name !== 'real') {
    const tasks = Object.keys(config[name])
    options($('task'),tasks)
    set('taskCount',tasks.length+' 项')
    set('groupLabel',name === 'robodojo' ? 'Seed' : '场景分组')
    set('layoutLabel',name === 'robodojo' ? 'Layout' : 'Instance')
    updateGroup()
  }
  validate()
}
function updateGroup() {
  options($('group'), Object.keys(config[platform][$('task').value] || {}))
  updateLayout()
}
function updateLayout() {
  const c = config[platform][$('task').value]?.[$('group').value]
  options($('layout'), c?.layouts || c || [])
  validate()
}
function validate() {
  if (!config) return
  const b = bench(), problem = config.reasons[b]
  const occupied = runs.find(r => r.owned && active(r))
  $('returnRun').hidden = !occupied || occupied.id === current
  $('returnRun').onclick = () => selectRun(occupied.id)
  const note = problem || (occupied ? '已有任务运行中' : b === 'franka' && config.franka_sim ?
    '当前连接 FR3 运动学模拟器，不会控制物理设备。' : '')
  set('warning',note)
  $('warning').hidden = !note
  $('launch').disabled = busy || occupied || !!problem || (platform === 'real' ? !$('instruction').value.trim() : !$('layout').value)
}
function reuse() {
  const r = data.info
  if (['franka','urai'].includes(r.bench)) {
    $('robot').value = r.bench
    $('instruction').value = r.instruction || ''
    choosePlatform('real')
  } else {
    choosePlatform(r.bench)
    const task = config[r.bench][r.task]
    if (!task) return warning('本机没有这条记录的任务配置')
    $('task').value = r.task
    updateGroup()
    $('group').value = r.bench === 'robodojo' ? String(r.seed) :
      Object.keys(task).find(k => task[k].seed === r.seed && task[k].part === r.part)
    updateLayout()
    $('layout').value = r.layout
  }
  if (Object.hasOwn(config.models,r.model)) $('model').value = r.model
  else warning('历史模型不在本机列表中，请重新选择模型。')
  validate()
  $('side').classList.add('open')
  $('side').scrollTop = 0
}
async function launch(payload) {
  busy = true
  validate()
  try {
    const {id} = await api('runs',payload)
    $('side').classList.remove('open')
    await selectRun(id)
    await refreshList()
  } catch(e) { warning(e.message); $('side').classList.remove('open') }
  finally { busy = false; validate() }
}
$('setup').onsubmit = event => {
  event.preventDefault()
  const robot = platform === 'real'
  const payload = {bench:bench(),task:robot ? $('instruction').value.trim() : $('task').value,
    group:$('group').value, layout:Number($('layout').value), model:$('model').value}
  if (!robot) return launch(payload)
  pending = payload
  const simulated = config.franka_sim && payload.bench === 'franka'
  set('safety',simulated ? '确认在 FR3 运动学模拟器上运行该任务。' :
    '模型将控制物理设备。请在现场确认设备正确、工作区无人、急停可用。网页停止无法代替硬件急停。')
  set('confirmGoal',names[payload.bench]+' · '+payload.model+'\n'+payload.task)
  $('confirm').showModal()
}
$('cancel').onclick = () => $('confirm').close()
$('accept').onclick = () => { $('confirm').close(); launch({...pending,confirm:true}) }
$('setupOpen').onclick = () => $('side').classList.add('open')
$('setupClose').onclick = () => $('side').classList.remove('open')
$('reuse').onclick = reuse
$('stopRun').onclick = async () => {
  $('stopRun').disabled = true
  try {
    await api('runs/'+current+'/stop',{})
    await load(current)
  } catch(e) { warning(e.message) }
  finally { $('stopRun').disabled = false }
}
for (const button of $('platform').children) button.onclick = () => choosePlatform(button.dataset.value)
$('task').onchange = updateGroup
$('group').onchange = updateLayout
$('instruction').oninput = $('robot').onchange = validate

function list() {
  const filter = $('filter').value.trim().toLowerCase().replaceAll('_',' ')
  const results = runs.filter(r => [pretty(r.task), names[r.bench],r.model,scene(r),r.instruction,status(r)[0]].join(' ').toLowerCase().includes(filter))
  set('total',results.length)
  const items = results.map(r => {
    const button = node('button')
    const [label,css] = status(r)
    button.title = [r.task,scene(r),r.model,label,new Date(r.started*1000).toLocaleString()].filter(Boolean).join(' · ')
    button.append(node('span',undefined,'dot '+css),node('b',pretty(['franka','urai'].includes(r.bench) ? r.instruction || r.task : r.task)),
      node('small',[names[r.bench],scene(r) || label].join('  ·  ')))
    button.classList.toggle('selected',r.id === current)
    button.onclick = () => selectRun(r.id)
    return button
  })
  $('runs').replaceChildren(...(items.length ? items : [node('p','暂无匹配记录','empty')]))
}
$('filter').oninput = list
async function refreshList() {
  runs = await api('runs')
  list()
  validate()
}
const cache = new Map()
async function imageTo(img, file) {
  const path = 'runs/'+current+'/'+file
  if (img.dataset.path !== path) img.hidden = true
  img.dataset.path = path
  try {
    if (!cache.has(path)) {
      const blob = await api(path,null,true)
      if (img.dataset.path !== path) return
      if (!cache.has(path)) cache.set(path, URL.createObjectURL(blob))
      if (cache.size > 32) {
        const key = cache.keys().next().value
        URL.revokeObjectURL(cache.get(key))
        cache.delete(key)
      }
    }
    img.src = cache.get(path)
    img.hidden = false
  } catch {
    if (img.dataset.path === path) img.hidden = true
  }
}
function timeline() {
  const groups = new Map()
  for (const img of data.images) {
    const id = img.cell+'-'+img.group
    if (!groups.has(id)) groups.set(id,[])
    groups.get(id).push(img)
  }
  const first = groups.get('0-start') || []
  let last = first
  frameList = []
  for (const cell of data.cells) {
    const frames = [...groups.values()].filter(g => g[0].cell === cell.cell)
    const cams = frames.filter(g => !g[0].group.startsWith('view'))
    const views = frames.filter(g => g[0].group.startsWith('view')).flat()
    cams.sort((a,b) => (a[0].group.startsWith('cell') ? 1 : 0)-(b[0].group.startsWith('cell') ? 1 : 0))
    for (const group of (cams.length ? cams : [last])) {
      frameList.push({cell, images:group, views})
      last = group
    }
  }
  if (!frameList.length) frameList = [{cell:null,images:first}]
  else if (first.length && frameList[0].images[0]?.group !== 'start') frameList.unshift({cell:null,images:first})
  $('observations').hidden = !frameList.some(frame => frame.views?.length)
  $('seek').max = frameList.length - 1
}
function enlarge(img) {
  if (!img?.naturalWidth || img.hidden) return
  $('enlarged').src = img.src
  $('enlarged').alt = img.alt
  $('lightbox').showModal()
}
function gallery({images, views = [], cell}) {
  const chosen = images.find(x => x.cam === camera) || images[0]
  const title = img => cameraNames[img.cam] || img.cam
  $('noImage').hidden = !!chosen
  $('frameLabel').hidden = $('pop').disabled = !chosen
  $('cameraGrid').dataset.count = images.length
  $('cameraGrid').classList.toggle('wide',data.info.bench === 'robocoliseum')
  const main = $('mainImage')
  if (chosen) {
    main.alt = title(chosen)
    imageTo(main,chosen.file)
    set('viewLabel',title(chosen))
    set('frameLabel',chosen.group === 'start' ? '初始画面' :
      (chosen.cell === cell?.cell ? '执行画面' : '上次画面')+' · '+chosen.cell)
  } else {
    set('viewLabel','')
    main.dataset.path = ''
    main.hidden = true
  }
  function preview(img, observation) {
    const button = node('button')
    const picture = node('img')
    picture.alt = ''
    imageTo(picture,img.file)
    button.append(picture,node('span',title(img)))
    button.title = (observation ? '放大' : '切换至')+title(img)
    button.onclick = observation ? () => enlarge(picture) : () => {
      camera = img.cam
      gallery(frameList[slot])
    }
    return button
  }
  $('cameras').replaceChildren(...images.filter(img => img !== chosen).map(img => preview(img,false)))
  $('observations').replaceChildren(node('span',views.length ? '模型观察' : '本段无额外观察图'),
    ...views.map(img => preview(img,true)))
}
$('pop').onclick = $('mainImage').onclick = () => enlarge($('mainImage'))
$('shut').onclick = () => $('lightbox').close()
function highlight(code) {
  const pattern = /(#.*)|("(?:[^"\\]|\\.)*"|'(?:[^'\\]|\\.)*')|\b(def|class|for|in|break|continue|return|if|else|elif|while|True|False|None|not|and|or|as|try|except|raise|import|from|pass|with|lambda)\b|\b(\d+(?:\.\d*)?)\b|\b(\w+)(?=\()/g
  const lines = code.split('\n').map(line => {
    const shown = node('div')
    let start = 0
    for (const match of line.matchAll(pattern)) {
      const css = match[1] ? 'comment' : match[2] ? 'str' : match[3] ? 'keyword' : match[4] ? 'num' : 'func'
      shown.append(line.slice(start,match.index),node('span',match[0],css))
      start = match.index + match[0].length
    }
    shown.append(line.slice(start))
    return shown
  })
  $('source').replaceChildren(...lines)
}
function render() {
  const {cell:c} = frameList[slot]
  const calls = c?.calls || []
  gallery(frameList[slot])
  $('seek').value = slot
  set('index',(slot+1)+' / '+frameList.length)
  $('previous').disabled = slot === 0
  $('forward').disabled = slot === frameList.length-1
  $('toggle').disabled = frameList.length < 2
  $('follow').hidden = !active(data.info) || follow
  const code = c?.code || ''
  $('copyBtn').disabled = !code
  if ($('source').dataset.key !== current+':'+c?.cell+':'+code.length) {
    highlight(code)
    $('source').scrollTop = c?.live ? $('source').scrollHeight : 0
    $('calls').scrollTop = $('output').scrollTop = 0
    $('source').dataset.key = current+':'+c?.cell+':'+code.length
  }
  set('codeState',c ? 'Cell '+pad(c.cell)+'  ·  第 '+c.turn+' 轮'+(c.live ? '  ·  执行中' : '') :
    data.cells.length ? '初始状态' : active(data.info) ? '等待模型' : '暂无代码')
  set('modelTime',c?.reply?.seconds != null ? '模型 '+c.reply.seconds+' s' : '')
  set('duration',c?.seconds != null ? '执行 '+c.seconds+' s' : '')
  set('callCount',calls.length+' 次调用')
  const lines = calls.map((a,i) => {
    const row = node('div',undefined,'call')
    const command = node('code')
    command.append(node('b','robot.'+a.name),'('+(a.args || '')+')')
    if (a.error || a.stop) command.append(node('div',a.error || a.stop,'error'))
    row.append(node('span',pad(i+1)),command,node('time',a.s != null ? a.s+' s' : '执行中'))
    return row
  })
  const last = data.events.at(-1)
  const activity = last?.status ? '网关 HTTP '+last.status+' · 第 '+last.attempt+' 次请求' : last ? '最近事件 · '+last.kind : '等待环境就绪'
  $('calls').replaceChildren(...(lines.length ? lines : [node('p',active(data.info) ? activity : '这段代码没有调用机器人','empty')]))
  $('output').replaceChildren(c?.output || '')
  if (c?.error) $('output').append(node('span','\n'+c.error,'error'))
  if (!c?.output && !c?.error) set('output',c?.live ? '正在执行…' : '暂无输出')
}
function header() {
  const r = data.info
  const [label,css] = status(r)
  set('suite',names[r.bench])
  set('scene',scene(r))
  set('status',label)
  $('status').className = 'badge '+css
  const robot = ['franka','urai'].includes(r.bench)
  set('name',robot ? names[r.bench]+(r.sim ? ' · 运动学模拟' : ' · 自定义任务') : pretty(r.task))
  set('goal',r.instruction || (active(r) ? '正在读取环境与任务信息…' : ''))
  set('modelName',r.model)
  $('modelName').title = [r.model,r.api,r.reasoning_effort].filter(Boolean).join(' · ')
  set('elapsed',clock(r.seconds ?? Math.max(0, (r.ended ?? Date.now()/1000) - r.started)))
  set('turns',r.turns ?? data.turns)
  set('steps',r.step ?? data.cells.at(-1)?.step_after)
  $('reuse').hidden = false
  $('stopRun').hidden = !(r.owned && r.state === 'running')
  const report = r.state === 'unconfirmed' ? '未能确认停止。请立即现场检查设备和急停。' :
    r.state === 'failed' ? '运行出错 · '+(r.end || '启动失败')+(r.owned ? ' · 记录目录 '+r.id : '') :
    data.finish?.summary ? '模型报告 · '+data.finish.summary : ''
  $('report').hidden = !report
  set('report',report)
}
function jump(i) {
  follow = false
  slot = Math.min(frameList.length-1, Math.max(0,i))
  render()
}
function pause() {
  clearInterval(moving)
  moving = null
  $('toggle').querySelector('use').setAttribute('href','#play')
  $('toggle').setAttribute('aria-label','播放')
}
function play() {
  if (slot === frameList.length-1) jump(0)
  $('toggle').querySelector('use').setAttribute('href','#pause')
  $('toggle').setAttribute('aria-label','暂停')
  moving = setInterval(() => {
    if (slot+1 >= frameList.length) pause()
    else jump(slot+1)
  },1800/Number($('speed').value))
}
$('toggle').onclick = () => moving ? pause() : play()
$('speed').onchange = () => { if (moving) { pause(); play() } }
$('previous').onclick = () => { pause(); jump(slot-1) }
$('forward').onclick = () => { pause(); jump(slot+1) }
$('seek').oninput = () => { pause(); jump(Number($('seek').value)) }
$('follow').onclick = () => { pause(); follow = true; slot = frameList.length-1; render() }
$('copyBtn').onclick = async () => {
  try {
    await navigator.clipboard.writeText(frameList[slot].cell.code)
    set('language','已复制')
    setTimeout(() => set('language','PYTHON'),1300)
  } catch { warning('浏览器未允许剪贴板访问，请选中代码复制。') }
}
async function load(id, initial=false) {
  const seq = ++requestId
  if (initial) loading = true
  let reply
  try { reply = await api('runs/'+id) }
  finally { if (initial) loading = false }
  if (seq !== requestId) return
  current = id
  data = reply
  header()
  timeline()
  if (initial) {
    follow = active(data.info)
    camera = ''
    slot = frameList.findIndex(item => item.cell)
    if (slot < 0) slot = 0
  }
  slot = follow ? frameList.length-1 : Math.min(slot,frameList.length-1)
  render()
  if (initial) { list(); validate() }
}
async function selectRun(id) {
  pause()
  $('side').classList.remove('open')
  warning('')
  try { await load(id,true) }
  catch(e) { warning(e.message) }
}
async function boot() {
  try {
    config = await api('config')
    $('reportOpen').hidden = !config.report
    options($('robot'),['franka','urai'],r => names[r]+(r === 'franka' && config.franka_sim ? ' · 模拟' : ''))
    if (!config.reasons.urai && config.reasons.franka) $('robot').value = 'urai'
    options($('model'),Object.keys(config.models),m => m+(config.models[m] === 'skydive' ? ' · Skydive' : ''))
    choosePlatform(platform)
    await refreshList()
    $('connection').classList.add('ok')
    set('connection','服务已连接')
    const first = runs.find(r => r.owned && active(r)) || runs.find(r => r.state === 'finished' && r.bench === 'robodojo') || runs.find(r => r.state === 'finished') || runs[0]
    if (first) await selectRun(first.id)
    else for (const id of ['toggle','previous','forward','copyBtn','pop']) $(id).disabled = true
  } catch(e) { warning(e.message); set('connection','连接失败'); return }
  let tick = 0
  setInterval(async () => {
    if (loading || document.hidden) return
    loading = true
    try {
      if (++tick % 8 === 0) await refreshList()
      if (current && active(data.info)) await load(current)
      $('connection').classList.add('ok')
      set('connection','服务已连接')
    } catch { $('connection').classList.remove('ok'); set('connection','连接中断') }
    finally { loading = false }
  },1200)
}
boot()
function compareTimes(rows) {
  $('comparison').hidden = !rows.length
  if (!rows.length) return
  const samples = $('compareSample'), mode = $('compareMode')
  const previous = samples.value
  const scopes = [...new Set(rows.map(r => r.scope))]
  options(samples,scopes)
  if (scopes.includes(previous)) samples.value = previous
  const signed = x => (x > 0 ? '+' : '') + Number(x).toFixed(2)
  const draw = () => {
    const sample = rows.filter(r => r.scope === samples.value)
    const total = sample.find(r => r.name === '策略总计')
    const stages = mode.value === '阶段'
    set('savings',total ? total.n+' 对同场景 · '+Number(total.old_s).toFixed(1)+' → '+
      Number(total.new_s).toFixed(1)+' 秒/局 · 耗时变化 '+signed(-total.points)+'%' : '')
    const head = node('tr')
    const labels = stages ? ['阶段','原版 (秒)','新版 (秒)'] : ['变化因素']
    labels.push('节省 (秒)','降幅 (百分点)','占净节省')
    head.append(...labels.map(label => node('th',label)))
    $('compareHead').replaceChildren(head)
    $('compareRows').replaceChildren(...sample.filter(r => r.group === mode.value).map(r => {
      const tr = node('tr')
      tr.append(node('td',r.name))
      if (stages) tr.append(node('td',Number(r.old_s).toFixed(2)),node('td',Number(r.new_s).toFixed(2)))
      tr.append(node('td',signed(r.delta_s),r.delta_s < 0 ? 'cost' : 'saving'),
        node('td',signed(r.points)),node('td',r.share ? Number(r.share).toFixed(1)+'%' : '—'))
      return tr
    }))
    set('compareNote',stages ? '按相同任务、seed 和布局配对。首个 SSE 事件含网络和排队等待。并行时间扣一次。' :
      '逐对拆分次数和单次耗时变化。窗口上传用新版首跳计时估算。网关和机器负载跨日变化，单项因果效果仍需消融验证。')
  }
  samples.onchange = mode.onchange = draw
  draw()
}

async function showReport(refresh=false) {
  try {
    const {stats:s,timing,groups,comparison=[]} = await api('report')
    compareTimes(comparison)
    const rate = x => (100 * x).toFixed(2)+'%'
    const count = s.counted + s.pending
    const metrics = [['已判分',s.counted+' / '+count], ['成功',s.ok+' · '+rate(s.ok/s.counted)],
      ['运行中',s.running], ['可重建轨迹',s.sft_ok]]
    $('audit').replaceChildren(...metrics.map(([label,value]) => {
      const div = node('div',label)
      div.append(node('b',value))
      return div
    }))
    $('phases').replaceChildren(...timing.map(row => {
      const div = node('div')
      const bar = node('progress')
      bar.value = Number(row.share)
      div.append(node('span',row.name),bar,node('b',Number(row.seconds_per_episode).toFixed(2)+' s'), node('b',rate(row.share)))
      return div
    }))
    set('scope',(s.pending ? '进行中，短局通常先完成。' : '')+'按 '+s.timing_complete+' 局完整计时统计，重叠时间优先计入模型请求。上传为首跳估计。更新于 '+new Date(s.time).toLocaleString())
    $('scores').replaceChildren(...groups.map(row => {
      const tr = node('tr')
      const title = node('td')
      const task = node('button',pretty(row.group))
      task.onclick = () => {
        $('analysis').close()
        $('filter').value = row.group
        $('side').classList.add('open')
        list()
        $('runs').scrollTop = 0
        $('filter').focus()
      }
      title.append(task)
      tr.append(title,node('td',row.ok+' / '+row.n),node('td',clock(Number(row.avg_s))),
        node('td',row.wins+' / '+row.losses),node('td',row.pairs))
      return tr
    }))
    if (!refresh && !$('analysis').open) $('analysis').showModal()
  } catch(e) { warning(e.message) }
}
$('reportOpen').onclick = () => showReport()
setInterval(() => { if ($('analysis').open && !document.hidden) showReport(true) },30000)
$('reportClose').onclick = () => $('analysis').close()
