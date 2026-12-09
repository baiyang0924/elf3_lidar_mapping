ARG ROS_BASE=ros:humble-ros-base-jammy@sha256:a18afd4a42ad603579d03b9012385dfeaf2e848423f0a6c41699766e7849c86c
FROM ${ROS_BASE} AS build
SHELL ["/bin/bash", "-c"]
WORKDIR /ws
COPY src /ws/src
RUN source /opt/ros/humble/setup.bash && colcon build --base-paths src --packages-select elf3_map

FROM build AS demo
ARG WHEEL_MIRROR=
ARG PIP_BOOTSTRAP=https://files.pythonhosted.org/packages/ef/7d/500c9ad20238fcfcb4cb9243eede163594d7020ce87bd9610c9e02771876/pip-24.3.1-py3-none-any.whl
COPY requirements.txt .
RUN python3 -c 'import sys,urllib.request; urllib.request.urlretrieve(sys.argv[1],"/tmp/pip.whl")' "$PIP_BOOTSTRAP" \
 && echo "3790624780082365f47549d032f3770eeb2b1e8bd1f7b2e02dace1afa361b4ed  /tmp/pip.whl" | sha256sum -c - \
 && opts=() && if [[ -n "$WHEEL_MIRROR" ]]; then opts+=(--no-index --find-links "$WHEEL_MIRROR" --trusted-host "$(python3 -c 'import sys,urllib.parse;print(urllib.parse.urlparse(sys.argv[1]).hostname)' "$WHEEL_MIRROR")"); fi \
 && PYTHONPATH=/tmp/pip.whl python3 -m pip install --target /opt/elf3-python --no-cache-dir "${opts[@]}" -r requirements.txt
ENV PYTHONPATH=/opt/elf3-python
COPY scripts scripts
COPY test test
COPY pytest.ini .
RUN python3 -m pytest -q
CMD ["bash","scripts/start.sh","demo"]
