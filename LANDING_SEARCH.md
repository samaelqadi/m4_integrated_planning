# Landing search

Adds takeoff and landing spots where a floor patch has none the robot can use, for example a narrow
visible far side of a gap, or a robot that cannot turn and needs to keep its takeoff heading.

- Code: `m4_planning_core/landing_search.py`
- Settings: `shared.landing_search` in `config/profiles/real_scale.yaml`. Remove the line to turn it off.
- Test: `test/test_landing_search.py`

Tested in simulation on the graph only, with every flight edge allowed. I, F and A were rerun on the 107
unseen maps (one seed, turning in place allowed): route success unchanged, no unsafe moves or errors.
Turning off was tested only on gap scenes and saved mission maps. Not yet run in the full integrated
mission and not tested on hardware. Some gap scenes can still be missed.
