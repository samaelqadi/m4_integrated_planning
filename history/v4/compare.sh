set -eu
echo profile,seed,nodes,edges,reachable,visited,xyz,moves,cost,turns,takeoffs,landings,generation_checks,priced,cache_hits,removed,peak_rss_KiB,status
for seed in 43 59; do
  for profile in F I A; do python3 compare.py "$profile" "$seed"; done
done
