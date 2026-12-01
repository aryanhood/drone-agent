FROM python:3.12-slim

WORKDIR /app

COPY pyproject.toml README.md ./
COPY src ./src
COPY postman ./postman

RUN pip install --no-cache-dir . && drone-ops generate-frames

EXPOSE 8080

CMD ["uvicorn", "drone_ops.api.app:app", "--host", "0.0.0.0", "--port", "8080"]
