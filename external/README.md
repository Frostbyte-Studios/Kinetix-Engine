# External Dependencies

This directory contains Git submodules and/or vcpkg-managed libraries.

## Submodules to Add

Run the following commands to initialize this project's dependencies:

```bash
# Add vcpkg (for heavy dependencies like gRPC, USD)
git submodule add https://github.com/microsoft/vcpkg.git external/vcpkg

# Add GLM (header-only math library)
git submodule add https://github.com/g-truc/glm.git external/glm

# Add spdlog (logging)
git submodule add https://github.com/gabime/spdlog.git external/spdlog

# Add QtNodes (node editor)
git submodule add https://github.com/paceholder/nodeeditor.git external/nodeeditor

# Add imgui (UI framework for gizmos)
git submodule add https://github.com/ocornut/imgui.git external/imgui

# Add ImGuizmo (transform handles)
git submodule add https://github.com/CedricGuillemet/ImGuizmo.git external/imguizmo

# Initialize vcpkg
./external/vcpkg/bootstrap-vcpkg.sh
```

## vcpkg Manifest

For USD and gRPC, use the `vcpkg.json` in the project root.
