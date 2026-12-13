# Reproduce the M4 replay screenshots

Open screenshots/index.html directly for the offline viewer. Select a scenario, choose an integrated or component layer and drag the action slider. Six captured PNGs are included.

To regenerate on Linux with Python 3.12, Python development headers, a C++17 compiler and Chromium, run from the extracted project root. The first command installs dependencies into your active environment. If chromium is absent from PATH, run python3 -m playwright install chromium before running screenshots.sh.

```sh
python3 -m pip install numpy==2.3.5 scipy==1.17.0 PyYAML==6.0.3 pybind11==3.1.0 matplotlib==3.10.8 playwright==1.62.0
bash screenshots.sh
```

The added replay/collect.py captures actual snapshots and decisions during hidden.run and checks the results against planner_correction/results/paired. Staging data in replay/data is regenerated locally. Only load trusted local data. The new replay/view.py opens the HTML canvas in Chromium and captures 6 screenshots. No network is needed after installation. Browser, font and platform differences can affect rendering.

Profile I, seed 433455 and trial rotation coefficient 0.5. Multiroom and maze allow rotation. Flight-assisted disables it. Integrated views use observed cells at the selected action. Graph and cost views use the most recently published revision. Locations at the same XY overlap, including vertical transitions. The cost layer colors translation edges. The planner shows the advisory path and first edge references. This is a 2D simulation replay. There is no hardware camera feed or original integrated GUI.
