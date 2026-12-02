# Dockerfile - team mpstme_skyquest's layer on the organisers' simulator image (T8 item 4).
#
#   docker build -t mpstme-skyquest-uavx .
#
# The organisers' image already has ROS 2, Gazebo, ArduPilot and every Python package our code
# uses (numpy, OpenCV with ArUco, pymavlink, PyYAML). This layer only adds our code at /workspace
# (where start_container.sh would mount it) and builds the kit's Gazebo plugins, so the image runs
# a mission without the repo folder. Large local folders are left out by .dockerignore.
FROM theamanansari/meity-uav-challenge:latest

COPY --chown=meitychallenge:meitychallenge . /workspace
WORKDIR /workspace

# The kit's own set-up step (.devcontainer/postCreate.sh): its Python requirements and its
# Gazebo plugins (uavsim/build).
RUN bash .devcontainer/postCreate.sh && mkdir -p /workspace/runs

CMD ["bash"]
