# Gento C++ SDK (local dependency)

The migrated local SDK is version 4.4.2. The Skye driver requires:

```text
include/{Common,L0Control,L1Robot,FileClient,Kinematics}/...
lib/x86_64/libGentoSDK.so
# or lib/aarch64/libGentoSDK.so on ARM64
```

Only x86_64 is present in the source project. The aarch64 directory contains a
placeholder README, not a working library. Obtain the matching ARM64 build
from your vendor SDK distribution before building on Thor/Orin.

SDK headers and shared libraries are copied locally but ignored by Git. No
redistribution grant was found in the inspected SDK README or license filenames.
Get the SDK from the vendor and reproduce the layout above, or point CMake to
an equivalent external layout with `-DGENTO_SDK_ROOT=/absolute/path/gento_sdk`.
This dependency is not made Apache-2.0 by the repository root license.
Do not force-add its payload to Git without established redistribution terms.
