FROM python:3.12-slim-bookworm@sha256:44cf1793efa7c7a476bb0f2cff81443f4a072c90c1cb127e2924933daa3e8c64

RUN apt-get update && apt-get install -y --no-install-recommends \
    libgl1-mesa-dri libglx-mesa0 libglfw3 novnc websockify \
    x11vnc xauth xdotool xvfb \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /lesson
COPY requirements.txt .
RUN python -m pip install --no-cache-dir -r requirements.txt
COPY elbow.xml policy.json policy.py run.py .
COPY viewer/start.sh /usr/local/bin/start-viewer
RUN useradd --create-home --uid 10001 teacher
USER teacher
EXPOSE 6080
CMD ["xvfb-run", "-a", "-s", "-screen 0 1280x720x24 +extension GLX", "sh", "/usr/local/bin/start-viewer"]
