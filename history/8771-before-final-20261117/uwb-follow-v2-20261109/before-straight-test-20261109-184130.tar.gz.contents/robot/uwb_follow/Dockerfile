# Indoor shadow build: no ROS, no DDS, no network, no chassis client.
# ARM64 base and Python version are pinned; rebuild only after verifying the
# base image still matches the dog's architecture.
FROM python:3.11.9-slim-bookworm

LABEL org.opencontainers.image.title="m20-uwb-follow-shadow" \
      org.opencontainers.image.version="1.1.0" \
      org.opencontainers.image.description="UWB AOA shadow observer; no motion output"

# Image defaults match the Compose defaults (1000:1000).  Compose can override
# both to the host account; the image build itself does not need to know it.
ARG UWB_UID=1000
ARG UWB_GID=1000

ENV PYTHONDONTWRITEBYTECODE=1 \
    PYTHONUNBUFFERED=1 \
    PYTHONPATH=/app \
    UWB_FOLLOW_CONFIG=/app/config.json \
    UWB_FOLLOW_LOG_DIR=/var/log/uwb-follow

WORKDIR /app

RUN groupadd --gid "${UWB_GID}" uwb \
    && useradd --uid "${UWB_UID}" --gid "${UWB_GID}" --no-create-home --shell /usr/sbin/nologin uwb \
    && mkdir -p /var/log/uwb-follow \
    && chown "${UWB_UID}:${UWB_GID}" /var/log/uwb-follow

COPY uwb_follow ./uwb_follow
COPY config.json ./config.json

USER ${UWB_UID}:${UWB_GID}

HEALTHCHECK --interval=5s --timeout=3s --start-period=10s --retries=3 \
    CMD ["python", "-m", "uwb_follow.healthcheck", "/tmp/uwb-follow/health", "--max-age", "5"]

ENTRYPOINT ["python", "-m", "uwb_follow"]
CMD ["--config", "/app/config.json"]
