# Kinetix Engine

**A high-performance, GPU-native procedural framework for game developers.**

We provide the architectural skeleton of Houdini with the speed of modern Vulkan compute. Currently focused on **world-class procedural terrain** and GPU-accelerated modeling.

<p align="center">
  <img width="1680" height="1050" alt="Kine" src="https://github.com/user-attachments/assets/046a270f-3472-47c4-8e22-c8efd73bf89b" />
</p>

---

## Architecture

```
┌─────────────────────────────────────────────────────┐
│                    Node Graph                       │
│  ┌─────┐    ┌─────────┐    ┌─────────┐              │
│  │ Box │───▶│Transform│───▶│ Scatter │              │
│  └─────┘    └─────────┘    └─────────┘              │
└─────────────────────────────────────────────────────┘
         ↓ Geometry class (GPU-friendly)
┌─────────────────────────────────────────────────────┐
│    Game Engines (Unity, Unreal, Godot, Custom)      │
│           via Shared Memory Bridge                  │
└─────────────────────────────────────────────────────┘
```

## Modules

| Module | Description | Status |
|---|---|---|
| `kernel/` | Geometry, Attributes | Core |
| `graph/` | Node system | Core |
| `terrain/` | Heightfield, Erosion | **Flagship** |
| `sops/` | Modeling operations | Functional |
| `simulation/` | Particles, Cloth | Framework |

## Contributing

See [CONTRIBUTING.md](CONTRIBUTING.md) for guidelines.

## License

MIT License - See [LICENSE](LICENSE) for details.
