#!/bin/bash

ubuntu_codename=$(lsb_release -sc)

apt-get update

mkdir tmp
cd tmp

chmod +x install_prereqs.sh
./install_prereqs.sh
cd ..
rm -rf tmp/
