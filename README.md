# vesccom

> C++ library for communicating with custom VESC motor control firmware

## Requirements

- CMake
- A CMake generator e.g. Make, Ninja
- C++20 compiler
- Boost

## Build

```sh
mkdir build
cmake -B build
cmake --build build
```

## Use with CMake

Only a static library target `vesccom` is added.

In `CMakeLists.txt`, add:
```cmake
add_subdirectory(vesccom)
```
before adding your target and add
```cmake
target_link_libraries(<target> vesccom)
```
after adding your target to link against `vesccom`.

## License

Licensed under GNU General Public License v3.0 only
([LICENSE](LICENSE) or <https://opensource.org/license/GPL-3.0>).

The project used code from `vedderb/bldc` (which is licensed under GPL-3.0) from
the beginning but was mis-licensed under Apache-2.0. Existing users should
review the licenses of projects using this library and take appropriate actions.

Note that `vedderb/bldc` did not mention GPL-3.0-only or GPL-3.0-or-later
specifically, so we assume GPL-3.0-only here.
