#!/bin/bash
docker build -t leggedrobotics/ocs2:1.0 -f Dockerfile .
# docker rm  $(docker ps -q -a)
# docker rmi $(docker images -f dangling=true -q)
