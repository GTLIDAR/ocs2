# Docker

Dockerfile setup that will run ros melodic and has all the necessary configurations for nvidia and easy deployment. See the Readme for the detailed install and usage documentation. 

# Install

## Docker
Obviously we need to install docker to use docker containers. If you don't have it installed yet, you can find thorough documentation on their website. Just go with the recommended installation.

https://docs.docker.com/engine/install/ubuntu/

## Nvidia Container Drivers
Because we are using graphics, we need to make sure that the docker container has access to the GPU. Which means installing driver for Nvidia. Nvidia has a good getting started install guide for nvidia-docker2, which will be needed to check the system.

https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/install-guide.html#installing-on-ubuntu-and-debian

## Building and configuring the dockerfile
As of the writing of this documentation, the Dockerfile is not stored in Dockerhub, or similar, and needs to be built on your system first. Just use the provided scripts.

```
# go to the appropriate directory
cd <path-to-docker-repo>/kdr

# build the dockerfile
# if you want to change the dockerfile, you will need to rerun this section of code to re-build the docker
./build.sh

# cleanup any dangling docker images that may show up and take up a bunch of storage
docker system prune

cd ..

# setup x11
./setup_display.sh

# everything should now be setup and good to dispatch
```

## Running the container
I have provided a very simple, but cohesive script for configuring the `docker run` command that will be needed to run the docker container. Simply call it in order to launch and enter the container.

```
cd <path-to-docker-repo>

# Run the docker container. This will MOUNT your ros package from your `catkin_ws` into `/kdr` in the docker and configure 
# everything (ports, env vars, x11, etc). 
./start_kdr.sh

```

Sudo is enabled with no password, so you can install ad-hoc packages if needed, but just remeber they will not be there the next time you boot the docker (you need to edit the dockerfile for that). While I think I exposed the correct ports and installed all the correct drivers, I'm sure there will be some issues. I have not setup any ports for connecting to hardware yet, but this can be adjusted in `start_kdr.sh` or `Dockerfile`.

# Troubleshooting

## OpenGL or any Graphics related problem
You can test to make sure that OpenGL has access to your nvidia drivers and X11 by using some simple visualizations. Once you enter the docker, run the following commands.

```
# In the kdr docker container
sudo apt-get install mesa-utils

# Run a simple visualization
glxgears
```

If `glxgears` doesn't show some spinning gears then your OpenGL is not properly configured. 
