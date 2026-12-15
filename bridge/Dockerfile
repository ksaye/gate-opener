FROM python:3.12-slim
RUN apt-get update && apt-get upgrade -y && rm -rf /var/lib/apt/lists/*
RUN pip install --no-cache-dir paho-mqtt==2.1.0
COPY bridge.py node_bridge.py /app/
ENV PYTHONUNBUFFERED=1
CMD ["python", "/app/bridge.py"]
