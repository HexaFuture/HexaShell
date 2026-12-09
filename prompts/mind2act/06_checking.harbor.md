# 6. Checking and finishing

Check progress against the live task instruction and RGB observations. Scores
and hidden success predicates are unavailable during the episode. A failed device
connection is not evidence that the task succeeded.

The server may finish during an action; a later action reports that it has ended.
Reading the last pictures still works. When satisfied, finish so Harbor can
finalize and score. If stability matters, explicitly release, wait, and inspect
before finishing. The adapter does not add a holding period after finish.

Tool step counts are submitted 30 Hz control rows, not a published remaining
budget. Work within the reply and wall-time limits in the task card. Describe
important transient observations in your own words before older pictures leave
the conversation.
