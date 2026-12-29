# Local Planner integrated publication checks

The tests ran from a clean Git archive of revision `089cfb61d146e60ad252f49440755374195177ae`. The native bridge was rebuilt from the archived source with `M4_COUNT_OPS=1`. The Local Planner manifest and six corresponding v2 upstream files matched before the build. Subsequent source-independent documentation and evidence additions do not change that executable source.

| Check | Result |
| --- | --- |
| [Local Planner regression](local_planner_publish_regression.log) | 177 passed |
| [V5 cost and transport regression](publish_v5_tests.log) | 41 passed |
| [Integrated native Stack](publish_stack_tests.log) | Three regression groups passed, including directed authorization, incremental updates and deferrals |
| [Mixed obstacle gap, rotation unavailable](publish_gap_mixed_off.json) | Full coverage, landing confirmed, 12 movements, all acceptance checks passed |
| [Fresh validation gap 13, rotation enabled](publish_gap_validation_13_on.json) | Full coverage, landing confirmed, 20 movements, all acceptance checks passed |

The last two missions received 13 and 21 incremental map publications, respectively. Both recorded zero unsafe approvals, execution collisions, unverified sweeps, unauthorized dispatches, duplicate dispatches and pricing failures. These are simulation controls with an independently evaluated completion certificate. The native Stack script was run using a compatible Matplotlib 3.10.8 installation and its optional Graph Generation timer hook was disabled. No final locked Local Planner mission evaluation was run.

The Local Planner's standalone source and historical qualification evidence are in [M4_Local_Planner](../../M4_Local_Planner/README.md). Its live Motion Controller and hardware interfaces remain provisional.
