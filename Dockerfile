FROM ros:humble-ros-base-jammy

ENV PYTHONUTF8=1 \
    PYTHONDONTWRITEBYTECODE=1

WORKDIR /app

RUN apt-get update \
    && apt-get install -y --no-install-recommends python3-pip \
    && rm -rf /var/lib/apt/lists/*

COPY requirements.txt ./
RUN python3 -m pip install --no-cache-dir -r requirements.txt

COPY . ./
RUN chmod +x docker/entrypoint.sh

HEALTHCHECK --interval=5s --timeout=3s --start-period=10s --retries=3 \
    CMD python3 -c "from pyModbusTCP.client import ModbusClient; import sys; values = ModbusClient(host='127.0.0.1', port=5020, auto_open=True).read_holding_registers(5, 1); sys.exit(0 if values and len(values) == 1 else 1)"

ENTRYPOINT ["./docker/entrypoint.sh"]
