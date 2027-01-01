#!/bin/bash
# snap.sh <commit> <name>: clean copy of a version, with the maps the exam needs
set -e; W=~/projects/office_go2/work; D=$W/exams/$2; [ -e $D ] && { echo "$D exists"; exit 1; }
mkdir -p $D; git -C ~/projects/free_go2 archive $1 go2_brain | tar -x -C $D
mkdir -p $D/go2_brain/maps; cp ~/projects/free_go2/go2_brain/maps/*.npz $D/go2_brain/maps/; echo "$2 = $(git -C ~/projects/free_go2 rev-parse --short $1), $(ls $D/go2_brain/maps | wc -l) maps"
