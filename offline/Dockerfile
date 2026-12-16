FROM koide3/direct_visual_lidar_calibration@sha256:82cf0a10ac9bc61d838515edced5433d69dbdc80f39987189d2aa45f818fdabd
# Upstream installs its ROS overlay under /root. Permit a non-root runtime user to traverse it.
RUN chmod 711 /root
ENV HOME=/tmp
WORKDIR /tmp
