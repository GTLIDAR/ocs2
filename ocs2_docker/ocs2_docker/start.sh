#!/usr/bin/env bash

##
## Docker start script for ocs2
## @author nboyd
## @version 1.0
##
# This file is meant to launch the docker of your choice. It is very configurable through shell. Feel free to modify it to your desire
# This script should be fairly flexible, so you can use it with any dockerfile you setup. Mostly just adjust the mount, ports, and environment info.
###################################
# Initialize workspace variables
###################################
ENV_INFO=""
STATUS=""
ARROW_RIGHT="--> "

# Mount Setup
MOUNT="$(pwd)/../../../../../:/ocs2"

# Port Setup
HTTP_PORT="-p 5000:5000 -p 3000:3000"

# Image Setup
IMAGE_NAME=ocs2 
IMAGE_VER=1.0

# Container Setup
CONTAINER_NAME=$(whoami)-${IMAGE_NAME}${IMAGE_VER}
UID_FLAG="-e UID=$(id -u)"

# Network Setup
HOST=""
REPO_URL="leggedrobotics"
NETWORK_IP=""

# Nvidia/OpenGL Setup
NVIDIA_LIBS="/usr/lib/nvidia-460"
NVIDIA_LIBS_32="/usr/lib32/nvidia-460"
DEVICE_DRIVERS="/dev/dri"
BASHRC=$(pwd)/../.bashrc

###################################
# Helper functions
###################################
usage() {
  echo "Usage: $0 [-h] [-i primary_network_interface] [-m mount ] [-n name] [-p]"
  echo "          -x <>   --xport <>      Disable visualizer ports."
  echo "          -i <>   --interface <>  Network interface. Used for X11."
  echo "          -m <>   --mount <>      Mount folder. Mapped to /ocs2 in container."
  echo "          -d <>   --data <>       Mount data folder. Mapped to /data in container."
  echo "          -s <>   --scenarios <>  Mount Scenarios folder. Mapped to /scenarios in container."
  echo "          -n <>   --name <>       Container name. Default: uname-dev."
  echo "          -N <>   --nvidia <>     Mount the Nvidia V418 libraries."
  echo "          -p <>   --port <>       Expose a specific port and map it to the host machine."
  echo "          -t <>   --tag <>.       Use an old docker image tag."
  echo "          -R <>   --root <>.      Run as root."
}

check_host_OS() {
  if [ "$(uname)" != "Linux" ]; then
    echo "You are attempting to run this script on an unsupported operating system."
    echo "If you believe this is an issue, report to {nathan.boyd}@gtri.gatech.edu"
    exit
  fi
}

configure_x11_docker_support() {
  STATUS="${STATUS}\n\tChecking docker container X11 support..."
  cp ~/.Xauthority ../
  STATUS="${STATUS}\n\t${ARROW_RIGHT}X11 Support configured!"
}

export_nvidia_libraries() {
    STATUS="${STATUS}\n\tConfiguring Nvidia library support..."

    if [ "$MOUNT_NVIDIA" == true ]; then

        # Check file exists
        if [ ! -e $BASHRC ]; then
            STATUS="${STATUS}\n\t${ARROW_RIGHT}Creating .bashrc file."
            touch $BASHRC
        fi  

        # Check if libraries have been sourced
        if [[ $(grep $NVIDIA_LIBS $BASHRC) != *$NVIDIA_LIBS* ]]; then
            STATUS="${STATUS}\n\t${ARROW_RIGHT}Sourcing libraries."
            # Push library paths
            echo "export PATH="$NVIDIA_LIBS/bin":${PATH}" >> $BASHRC
            echo "export LD_LIBRARY_PATH="$NVIDIA_LIBS:NVIDIA_LIBS_32":${LD_LIBRARY_PATH}" >> $BASHRC
        fi

        STATUS="${STATUS}\n\t${ARROW_RIGHT}Libraries mounted!"

        MOUNT_NVIDIA_CMDS="--volume $NVIDIA_LIBS:$NVIDIA_LIBS
        --volume $NVIDIA_LIBS_32:$NVIDIA_LIBS_32
        --device $DEVICE_DRIVERS"
    else
        STATUS="${STATUS}\n\t${ARROW_RIGHT}Nvidia libraries not mounted. Use '-N' to enable."
    fi
}

create_docker_cmd() {
  local cmd=" docker run
        --privileged
        --rm -it
        --runtime=nvidia
        --name ${CONTAINER_NAME}${ROOT_POSTFIX:+"${ROOT_POSTFIX}"}
        --env "DISPLAY=unix$DISPLAY"
        ${UID_FLAG:+"${UID_FLAG}"}
        $HTTP_PORT $X_OVERLAY_FLAGS $PORT_FLAG
        --volume /tmp/.X11-unix:/tmp/.X11-unix:rw
        --volume $MOUNT $MOUNTDATA
        ${MOUNT_NVIDIA:+"${MOUNT_NVIDIA_CMDS}"}
        -w /ocs2 $REPO_URL/$IMAGE_NAME:$IMAGE_VER"
  echo "$cmd"
}

# Command to display
# $1 - command string
# $2 - delimeter to split string
display_cmd() {
  IFS=$'\n'
  for cmd in $1; do
    echo "$cmd"
  done
}

# NOTE - Currently unused
configure_host_ip() {
  STATUS="${STATUS}\n\tSetting up host IP..."

  if [ "$(uname)" == "Linux" ]; then
    NETWORK_IP=$(hostname -I | awk '{print $1}')
  elif [ "$(uname)" == "Darwin" ]; then
    NETWORK_IP=$(ipconfig getifaddr en0)
  fi

  STATUS="${STATUS}\n\t${ARROW_RIGHT}Host IP: ${NETWORK_IP}"
  STATUS="${STATUS}\n\t${ARROW_RIGHT}Host IP configuration complete."
}

# NOTE - Currently unused
verify_remote_x11_docker_support() {
  STATUS="${STATUS}\n\tChecking REMOTE docker container X11 support..."
  rm XContainerAuthority
  touch XContainerAuthority
  xauth nlist "$DISPLAY" | sed -e 's/^..../ffff/' | xauth -f "$(pwd)"/XContainerAuthority nmerge -
  STATUS="${STATUS}\n\t${ARROW_RIGHT}REMOTE X11 Support configured!"
}

###################################
# Main (Begin Script)
###################################

# Read command line arguments
while [ "$1" != "" ]; do
  case $1 in
    -x | --xport)                             X_FLAG=""
                                              HTTP_PORT=""
                                              ;;
    -i | --interface)                         NETWORK_INTERFACE=$1
                                              ;;
    -m | --mount)                             MOUNT="$1:/ocs2"
                                              ;;
    -d | --data)                              MOUNTDATA="-v $1:/data"
                                              ;;
    -s | --scenarios)                         MOUNTDATA="-v $1:/scenarios"
                                              ;;
    -n | --name)                              CONTAINER_NAME=$1
                                              ;;
    -N | --nvidia)                            MOUNT_NVIDIA=true
                                              ;;
    -p | --port)                              PORT_FLAG="$PORT_FLAG -p $1:$1"
                                              ;;
    -t | --tag)                               IMAGE_VER=$1
                                              ;;
    -R | --root)                              UID_FLAG=
                                              ROOT_POSTFIX="-root"
                                              ;;
    -h | --help)
                                              usage
                                              exit
                                              ;;
    *)
                                              usage
                                              exit 1
                                              ;;
  esac
  shift
done

################
# Function Calls
################
check_host_OS
configure_x11_docker_support
export_nvidia_libraries

docker_cmd=$(create_docker_cmd)

# Execute docker container start
echo "******************************************************"
echo -e "Environmental Setup:" "\n\t${ENV_INFO}"
echo 
echo -e "Docker Command:" "\n$(display_cmd "$docker_cmd")"
echo
echo -e "Status Messages:" "${STATUS}"
echo "******************************************************"
eval "$(echo "$docker_cmd" | tr -d '\n')"
