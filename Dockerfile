FROM ros:humble-ros-base

RUN apt-get update \
 && apt-get install -y --no-install-recommends python3-colcon-common-extensions python3-pytest \
 && rm -rf /var/lib/apt/lists/*

WORKDIR /ws
COPY src src
RUN . /opt/ros/humble/setup.sh && colcon build --event-handlers console_direct+ 

COPY scripts scripts
COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh scripts/*.sh

ENV ROBOTS=18 PORT=8080
EXPOSE 8080
ENTRYPOINT ["/entrypoint.sh"]
CMD ["ros2", "launch", "battery_swarm", "swarm.launch.py"]
