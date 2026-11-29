#!/bin/bash
cd /home/misys/shared_dir/claude_work/lattice_pp
until [ -f ab17.out ]; do sleep 60; done
bash abrun18.sh
