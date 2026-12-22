# CoLI (IROS 2026) - headless replication image, CPU only.
#
# Runs CoLI's unmodified leader/follower programs and LeRobot plugins against
# emulated Dynamixel servos, and checks the CAD dimensions and the workspace
# given in the paper. No robot is needed.
#
# Build:
#   docker build -t osrr/tangrobot__coli:demo .
# Run (about three minutes):
#   docker run --rm osrr/tangrobot__coli:demo
# Keep the logs and the recorded dataset (<outdir> writable by uid 1000):
#   docker run --rm -e DEMO_OUT=/out -v <outdir>:/out osrr/tangrobot__coli:demo
FROM python:3.10-slim-bookworm

ENV PYTHONDONTWRITEBYTECODE=1 PIP_NO_CACHE_DIR=1

RUN apt-get update \
    && apt-get install -y --no-install-recommends ffmpeg libgl1 libglib2.0-0 gcc libc6-dev linux-libc-dev \
    && rm -rf /var/lib/apt/lists/*

# lerobot 0.4.3 is the last release before the paper's 2026-02 references.
RUN pip install --extra-index-url https://download.pytorch.org/whl/cpu \
        torch==2.7.1+cpu torchvision==0.22.1+cpu lerobot==0.4.3 dynamixel-sdk==3.7.31

RUN useradd --create-home --uid 1000 coli
COPY --chown=coli:coli . /opt/coli
WORKDIR /opt/coli

# Install unmodified copies of the two LeRobot plugins.
RUN for kind in robot teleoperator; do \
        cp -r docker/demo/plugins/$kind /tmp/$kind \
        && cp -r Software/Lerobot/lerobot_${kind}_soft_continum_9 /tmp/$kind/ \
        && pip install --no-deps /tmp/$kind \
        && rm -r /tmp/$kind || exit 1; \
    done

USER coli
CMD ["python", "-u", "docker/demo/run_demo.py"]
