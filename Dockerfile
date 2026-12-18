FROM ubuntu:20.04

ARG UBUNTU_ARCHIVE=http://ports.ubuntu.com/ubuntu-ports

RUN sed -i "s|http://ports.ubuntu.com/ubuntu-ports|${UBUNTU_ARCHIVE}|g" /etc/apt/sources.list \
    && apt-get update \
    && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
        binutils build-essential ca-certificates cmake pkg-config \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /work
