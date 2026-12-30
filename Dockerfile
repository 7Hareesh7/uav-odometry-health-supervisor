FROM ros:noetic-ros-base
COPY . /submission
WORKDIR /submission
RUN rm -rf catkin_ws && ./setup.sh
