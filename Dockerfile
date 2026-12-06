FROM node:22-alpine AS ui-builder

WORKDIR /ui
COPY frontend/package*.json ./
RUN npm ci
COPY frontend/index.html frontend/tsconfig.json frontend/vite.config.ts ./
COPY frontend/src ./src
RUN npm run build

FROM python:3.12.10-slim

WORKDIR /app

ENV PYTHONDONTWRITEBYTECODE=1 \
    PYTHONUNBUFFERED=1 \
    PYTHONPATH=/app/src

RUN apt-get update && apt-get install -y --no-install-recommends \
    ca-certificates \
    libstdc++6 \
    && rm -rf /var/lib/apt/lists/*

COPY requirements-skycrew.txt .
RUN pip install --no-cache-dir -r requirements-skycrew.txt

COPY src/skycrew /app/src/skycrew
COPY scripts /app/scripts
COPY --from=ui-builder /ui/dist /app/frontend/dist

EXPOSE 8000

CMD ["uvicorn", "--factory", "skycrew.api:create_app", "--host", "0.0.0.0", "--port", "8000", "--timeout-keep-alive", "65"]
