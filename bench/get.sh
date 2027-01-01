S="-o BatchMode=yes -o ConnectTimeout=8 -o HostKeyAlias=${NEO:?his address}"; cd ${BENCH:-$HOME/projects/office_go2/work/bench}
rsync -a -e "ssh $S" "unitree@${NEO:?his address}:probe/test/*.npz" out/; rsync -a -e "ssh $S" --include='run_20261229*' --include='run_2026123*' --exclude='*' unitree@${NEO:?his address}:free_go2/go2_brain/logs/ runs/; ls -t runs | head -3
