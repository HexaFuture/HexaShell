FROM python:3.12-slim-bookworm

ARG PIP_INDEX_URL=https://pypi.org/simple
RUN apt-get update && apt-get install -y --no-install-recommends curl libseccomp2 \
    && rm -rf /var/lib/apt/lists/*
COPY requirements.txt /tmp/requirements.txt
RUN pip install --no-cache-dir --index-url "$PIP_INDEX_URL" -r /tmp/requirements.txt
COPY hexashell/ /opt/hexashell/hexashell/
COPY prompts/ /opt/hexashell/prompts/
COPY devices/ /opt/devices/
COPY integrations/ /opt/hexashell/integrations/
ENV PYTHONPATH=/opt/hexashell:/opt/devices PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1
WORKDIR /app
RUN ln -s /opt/devices /app/devices
