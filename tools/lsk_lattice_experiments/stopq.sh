pgrep -af 'abrun15|abrun16|lqx.sh|ab15.out' | grep -v pgrep
for p in $(pgrep -f 'abrun15|abrun16|lqx.sh|ab15.out'); do kill $p; done
sleep 1; echo after; pgrep -af 'abrun|lqx|myrun' | grep -v pgrep | cut -c1-120
