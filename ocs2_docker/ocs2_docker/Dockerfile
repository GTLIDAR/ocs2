FROM ros:noetic

WORKDIR /ocs2
COPY . .
RUN apt-get update && apt-get install -y wget lsb-release pkg-config zip g++ zlib1g-dev unzip python

# installs 
RUN apt-get update \
  && apt-get install -y ssh \
    build-essential \
    gcc \
    g++ \
    gdb \
    clang \
    cmake \
    rsync \
    nano \
    tar \
    python3 \
    python3-pip \
  && apt-get clean

# Install Dependencies
RUN apt-get install -y libeigen3-dev
RUN apt-get install -y libglpk-dev libboost-dev
RUN apt-get install -y git
# RUN apt-get install -y catkin
RUN apt-get install -y doxygen doxygen-latex

# Install the best editor
RUN apt-get install -y vim tmux

# ROS1 Installs
# ocs2
RUN apt-get install -y ros-noetic-pybind11-catkin python3-catkin-tools
RUN apt-get install -y liburdfdom-dev liboctomap-dev libassimp-dev
RUN apt-get install -y ros-noetic-rqt-multiplot  

RUN apt-get install -y git-man less libcurl3-gnutls liberror-perl
RUN apt-get install -y python-pkg-resources
RUN apt-get install -y python-backports.functools-lru-cache python-bs4 python-chardet python-html5lib python-six python-soupsieve python-webencodings python-lxml-dbg python-lxml-doc python-numpy
RUN apt-get install -y curl gdal-data gstreamer1.0-plugins-base i965-va-driver intel-media-va-driver iso-codes libaacs0 libaec0 libaom0 libarmadillo9 libarpack2 libavcodec-dev libavcodec58 libavformat-dev libavformat58 \
 libavresample-dev libavresample4 libavutil-dev libavutil56 libbdplus0 libbluray2 libcap2-bin libcdparanoia0 libcfitsio8 libcharls2 libchromaprint1 libcodec2-0.9 libcurl4 libcurl4-openssl-dev libdap25 \
 libdapclient6v5 libdc1394-22 libdc1394-22-dev libepsilon1 libexif-dev libexif-doc libexif12 libfreeimage3 libfreexl1 libfyba0 libgdal26 libgdcm-dev libgdcm3.0 libgeos-3.8.0 libgeos-c1v5 libgeotiff5 \
 libgif7 libgl1-mesa-dev libgl2ps1.4 libgles-dev libgles1 libgles2 libglvnd-dev libgme0 libgphoto2-6 libgphoto2-dev libgphoto2-l10n libgphoto2-port12 libgsm1 libgstreamer-plugins-base1.0-0 \
 libgstreamer1.0-0 libhdf4-0-alt libhdf5-103 libhdf5-openmpi-103 libigdgmm11 libilmbase-dev libilmbase24 libjbig-dev libjpeg-dev libjpeg-turbo8-dev libjpeg8-dev libjxr0 libkmlbase1 libkmldom1 \
 libkmlengine1 liblept5 liblzma-dev libmp3lame0 libmpg123-0 libnetcdf-c++4 libnetcdf15 libnspr4 libnss3 libogdi4.1 libogre-1.9-dev libogre-1.9.0v5 libopencv-calib3d-dev libopencv-calib3d4.2 \
 libopencv-contrib-dev libopencv-contrib4.2 libopencv-core-dev libopencv-core4.2 libopencv-dev libopencv-dnn-dev libopencv-dnn4.2 libopencv-features2d-dev libopencv-features2d4.2 libopencv-flann-dev \
 libopencv-flann4.2 libopencv-highgui-dev libopencv-highgui4.2 libopencv-imgcodecs-dev libopencv-imgcodecs4.2 libopencv-imgproc-dev libopencv-imgproc4.2 libopencv-ml-dev libopencv-ml4.2 \
 libopencv-objdetect-dev libopencv-objdetect4.2 libopencv-photo-dev libopencv-photo4.2 libopencv-shape-dev libopencv-shape4.2 libopencv-stitching-dev libopencv-stitching4.2 libopencv-superres-dev \
 libopencv-superres4.2 libopencv-ts-dev libopencv-video-dev libopencv-video4.2 libopencv-videoio-dev libopencv-videoio4.2 libopencv-videostab-dev libopencv-videostab4.2 libopencv-viz-dev \
 libopencv-viz4.2 libopencv4.2-java libopencv4.2-jni libopenexr-dev libopenexr24 libopengl-dev libopengl0 libopenmpt0 libopus0 liborc-0.4-0 libpam-cap libpng-dev libpng-tools libpoppler97 libpq5 \
 libproj15 libprotobuf17 libqhull7 libraw1394-11 libraw1394-dev libraw1394-tools libraw19 libshine3 libsnappy1v5 libsocket++1 libsoxr0 libspatialite7 libspeex1 libssh-gcrypt-4 libsuperlu5 \
 libswresample-dev libswresample3 libswscale-dev libswscale5 libsz2 libtbb-dev libtbb2 libtesseract4 libtheora0 libtiff-dev libtiffxx5 libtwolame0 liburiparser1 libusb-1.0-0 libva-drm2 libva-x11-2 \
 libva2 libvdpau1 libvisual-0.4-0 libvorbisenc2 libvpx6 libvtk6.3 libwavpack1 libwebpmux3 libx264-155 libx265-179 libxerces-c3.2 libxvidcore4 libyaml-cpp-dev libyaml-cpp0.6 libzvbi-common libzvbi0 \
 mesa-va-drivers mesa-vdpau-drivers odbcinst odbcinst1debian2 opencv-data proj-bin proj-data python3-opencv python3-pykdl ros-noetic-angles ros-noetic-cv-bridge ros-noetic-filters \
 ros-noetic-xacro ros-noetic-octomap ros-noetic-grid-map-core ros-noetic-grid-map-cv ros-noetic-grid-map-ros ros-noetic-image-transport ros-noetic-interactive-markers ros-noetic-laser-geometry ros-noetic-map-msgs ros-noetic-media-export \
 ros-noetic-resource-retriever ros-noetic-rviz ros-noetic-tf2-eigen ros-noetic-tf2-geometry-msgs ros-noetic-grid-map-rviz-plugin ros-noetic-robot-state-publisher va-driver-all vdpau-driver-all


# grid map
RUN apt-get install -y ros-noetic-grid-map-msgs

RUN apt-get update
# install wall of dependencies
RUN apt-get install -y fonts-liberation graphviz libann0 libcdt5 libcgraph6 libgd3 libgts-0.7-5
RUN apt-get install -y libgts-bin libgvc6 libgvpr2 liblab-gamut1 liborocos-kdl-dev liborocos-kdl1.4
RUN apt-get install -y libpathplan4 ros-noetic-kdl-parser ros-noetic-tf ros-noetic-tf2
RUN apt-get install -y ros-noetic-tf2-kdl ros-noetic-tf2-msgs ros-noetic-tf2-py ros-noetic-tf2-ros
RUN apt-get install -y ros-noetic-urdf


# nvidia-docker hooks
RUN dpkg --add-architecture i386 && \
    apt-get update && apt-get install -y --no-install-recommends \
        libxau6 libxau6:i386 \
        libxdmcp6 libxdmcp6:i386 \
        libxcb1 libxcb1:i386 \
        libxext6 libxext6:i386 \
        libx11-6 libx11-6:i386 && \
    rm -rf /var/lib/apt/lists/*

# nvidia-container-runtime
ENV NVIDIA_VISIBLE_DEVICES \
        ${NVIDIA_VISIBLE_DEVICES:-all}
ENV NVIDIA_DRIVER_CAPABILITIES \
        ${NVIDIA_DRIVER_CAPABILITIES:+$NVIDIA_DRIVER_CAPABILITIES,}graphics,compat32,utility

RUN echo "/usr/local/nvidia/lib" >> /etc/ld.so.conf.d/nvidia.conf && \
    echo "/usr/local/nvidia/lib64" >> /etc/ld.so.conf.d/nvidia.conf

# Required for non-glvnd setups.
ENV LD_LIBRARY_PATH /usr/lib/x86_64-linux-gnu:/usr/lib/i386-linux-gnu${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}:/usr/local/nvidia/lib:/usr/local/nvidia/lib64

# Install python requirements
COPY requirements.txt /opt/app/requirements.txt
WORKDIR /opt/app
RUN pip3 install -r requirements.txt
COPY . /opt/app
WORKDIR /ocs2

# Setting up sudo for users
RUN apt-get update && apt-get install -y sudo
RUN adduser --disabled-password \
--gecos '' docker
RUN adduser docker sudo
# RUN useradd -m docker && echo "docker:docker" | chpasswd && adduser docker sudo
RUN echo '%sudo ALL=(ALL) NOPASSWD:ALL' >> \
/etc/sudoers
USER docker
# RUN sudo chown docker /ocs2
RUN sudo apt-get update 

ENV ROS_PACKAGE_PATH /opt/ros/$ROS_DISTRO/share

# ports
EXPOSE 5000 3000

# ENTRYPOINT ["/entrypoint.sh"]
CMD /bin/bash
