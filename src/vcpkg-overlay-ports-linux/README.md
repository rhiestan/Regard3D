# vcpkg overlay ports for Linux only

Like `../vcpkg-overlay-ports`, but not wired in via `../vcpkg-configuration.json`: a changed
port has a new ABI hash everywhere, so vcpkg would rebuild it on Windows and macOS too, for
fixes that only matter on Linux. The Linux CI job passes this directory with `--overlay-ports`;
do the same for a local Linux build:

```sh
vcpkg install --x-manifest-root=src --overlay-ports=src/vcpkg-overlay-ports-linux ...
```

## `wxwidgets` — crash when choosing a folder

In wxGTK 3.3.1 with GTK 3.20 or later, confirming the folder dialog of a `wxDirPickerCtrl`
crashes (new project dialog, properties dialog; Regard3D #46). The dialog that is shown is not
the one the result is read from. `gtk-dirpicker-crash.patch` is the upstream fix, wxWidgets
commit ded7c610, which is in 3.3.2. The rest is the baseline's port. Delete the overlay when
the baseline has wxWidgets 3.3.2 or later.
