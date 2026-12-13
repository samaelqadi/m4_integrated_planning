set -eu
head -1 paired.csv
for seed in 43 59; do
  for profile in F I; do python3 compare.py "$profile" "$seed" multiroom_development; done
done
