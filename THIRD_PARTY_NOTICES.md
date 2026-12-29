# Third-party notices

The WindWiz packages use external libraries and tools under their own licenses.
This repository's Apache-2.0 license applies to the WindWiz material.

| Component | Use | License information |
| --- | --- | --- |
| WindWiz camera SDK | Camera access and depth processing | Apache-2.0. See the SDK's LICENSE, NOTICE and THIRD_PARTY_NOTICES.md. |
| ROS 2 and RViz | Middleware, messages, launch, visualization and tests | See each dependency's package.xml and accompanying license files. |
| [OpenCV](https://opencv.org/license/) | Image processing | Apache-2.0 for 4.5.0 and later 4.x releases. Check the installed distribution for additional notices. |
| [Qt 6 Widgets](https://doc.qt.io/qt-6/licensing.html) | Optional RViz display | See the license terms of the Qt distribution used for the build. |

When bundling dependencies, include the license texts and notices required by
the exact versions shipped. This list does not replace those files.
