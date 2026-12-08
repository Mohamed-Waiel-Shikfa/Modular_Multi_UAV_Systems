# OpenCL build headers

The three unmodified headers in `CL/` came from the official KhronosGroup
OpenCL-Headers repository, retrieved 22 November 2026:
https://github.com/KhronosGroup/OpenCL-Headers/tree/main/CL

Their Apache 2.0 licence and copyright notices are retained. See
`LICENSE.OpenCL-Headers`. Only declarations needed to build the small host
runtime are vendored; the OpenCL ICD and GPU driver are external dependencies.

SHA-256 of the checked-in header content:

```json
{
  "cl.h": "a5558d666fa0ab4a0a337b89fe72d82591e088d5e8a5532c63c6988a6258ecca",
  "cl_platform.h": "4525bf75d1745114f384a88b49e7912b0d6b45f384e4d2e6f88ae96811a32bf0",
  "cl_version.h": "1e571dd68566330dd066cf778e07909a3cabeb2b969c5578c60f14baba7df1af"
}
```
