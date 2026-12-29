# Integrated release provenance

The Graph Generation refresh is documented in [GRAPH_GENERATION_UPDATE.md](GRAPH_GENERATION_UPDATE.md).
The following section records the earlier Local Planner v1.0 publication.

## Local Planner v1.0 baseline

The integrated main branch was advanced from `1f50c05b6184541be954836ab224fd5a77d91239` to the previously published `local-observation-recovery` revision `fb016237bf16b287e1c170db4fc896a359c563d5`. Its two existing commits preserve observation targets and reopen temporary local movement exclusions when the observed evidence changes.

The exact tested Stack is from the supplied `M4_Pre_Local_Planner_Fresh_Start_v2.zip` (SHA-256 `62db7a2c04a52b9fd245fd0ff6f217c45dd4b001851be66d1fea8d22c1ea30a5`). The archive contains a confirmed-anchor recovery fix in `integration/stack.py` beyond that remote branch. This release includes that source correction verbatim. The V5 source, Graph Generation entry point, native Global Planner header and native binding are byte-identical to the tested v2 source. The original branch's upstream research files are preserved. The validation-only dependency `pybind11==3.1.0` is included in the existing test extras to match the tested bundle.

The `M4_Local_Planner/` directory contains the standalone selected package from `samaelqadi/m4-local-planner-final`, with its separate source integrity manifest. The core planner input and output interfaces are unchanged. The additional architecture PDF and code-level interface document describe the simulation integration, including the still-provisional live Motion Controller contract.

No new changes were made to Graph Generation, V5 equations, or the Global Planner routing algorithm during this release. The existing two recovery commits are incorporated in main. Final locked evaluations were excluded from the selected release qualification.
