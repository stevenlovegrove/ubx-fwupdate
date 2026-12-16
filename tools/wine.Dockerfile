FROM debian:bookworm
RUN dpkg --add-architecture i386 && apt-get update && \
    DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends wine wine32 wine64 && \
    rm -rf /var/lib/apt/lists/*
RUN useradd -m w
USER w
ENV WINEDEBUG=-all WINEPREFIX=/home/w/.wine
RUN wineboot -i 2>/dev/null; wineserver -w; true
WORKDIR /fw
