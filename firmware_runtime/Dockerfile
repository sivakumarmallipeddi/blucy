FROM ubuntu:22.04

RUN apt-get update \
    && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
       libmosquitto1 libstdc++6 mosquitto mosquitto-clients

COPY baseline.sh /usr/local/bin/baseline.sh
COPY full_stack.sh /usr/local/bin/full_stack.sh
ENTRYPOINT ["bash", "/usr/local/bin/baseline.sh"]
