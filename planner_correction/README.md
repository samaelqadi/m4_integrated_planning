# Reproduction

Run from the stack root with the dependencies listed in README.md. Use a working copy because results are overwritten.

```sh
export OPENBLAS_NUM_THREADS=1
sha256sum -c locked.sha256
M4_COUNT_OPS=1 bash build.sh
python3 planner_correction/evaluate.py paired
python3 planner_correction/evaluate.py certificate
python3 planner_correction/summarize.py
python3 planner_correction/validate_results.py
bash build.sh
bash regress.sh
python3 planner_correction/replay.py development open_room I enabled natural
```

Use the production build without counters for deployment. The paired campaign checks eight original held-out layouts with both rotation settings for each profile. The separate certificate campaign checks the two development layouts. The simulator supplies a trusted positive observation result only after independently counting all free floor cells and air voxels. See manifest.json for the fixed seed, families and observation settings. Historical results in history/heading_pass and the root CSVs predate these fixes.
