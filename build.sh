#!/usr/bin/bash 

#
# Simple script to invoke cmake with flags for local installation
#
# NOTE: Run from *WITHIN* desired build location directory
#

DirLocalInstall=/tmpLocal/  # local installation (e.g. for development)
DirRepoTop=/repos/          # parent directory holding repository(s)

cmake \
 -DCMAKE_BUILD_TYPE=Release \
 -DCMAKE_INSTALL_PREFIX=${DirLocalInstall}/ \
 -DCMAKE_PREFIX_PATH=${DirLocalInstall}/ \
 -S ${DirRepoTop}/Rigibra \
&& \
 cmake --build . --target all -j `nproc` \
&& \
 ctest -j `nproc` --progress \
 ;
