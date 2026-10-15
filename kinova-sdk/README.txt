Kinova Gen2 SDK 1.5.1 (Ubuntu amd64)

This user-space installation was extracted from the supplied Ubuntu 16.04 SDK
payload because this environment cannot write system directories. It includes:

- API headers and shared libraries in API/
- GUI tools and examples in GUI/
- C/C++ examples in Examples/
- Robot configuration utilities in RobotConfiguration/
- API documentation in Documentation/

For a shell session, load the SDK paths with:

    . ./kinova-sdk/env.sh

The supplied udev rule is in udev/10-kinova-arm.rules. A system administrator
must copy it to /etc/udev/rules.d/ and reload udev before USB access works for
an ordinary user.

The Development Center binary is from the legacy Ubuntu package and may need
the discontinued GStreamer 0.10 runtime on newer Ubuntu releases. The API
libraries themselves have no unresolved shared-library dependencies here.
