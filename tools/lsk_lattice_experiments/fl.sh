cd /home/misys/shared_dir/claude_work/lattice_pp
for r in results/ii99r1_s*; do n=${r#results/}; echo "== $n"; python3 fastlap.py $n 2>&1 | head -4; done
