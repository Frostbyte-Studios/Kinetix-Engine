# Contributing to Kinetix Engine

Thank you for your interest in contributing to Kinetix! This document outlines the guidelines for contributing to this open-source project.

## License

Kinetix is licensed under the **MIT License**. By contributing, you agree that your contributions will be licensed under the same license.

## Code of Conduct

Be respectful, inclusive, and constructive. We welcome contributors of all skill levels.

## How to Contribute

### Reporting Issues
- Use GitHub Issues for bug reports and feature requests.
- Include steps to reproduce bugs and your environment details (OS, Qt version, Vulkan version).

### Pull Requests
1. **Fork** the repository.
2. Create a **feature branch** (`git checkout -b feature/my-feature`).
3. Make your changes with clear, descriptive commit messages.
4. Ensure your code follows the existing style (C++20, Qt conventions).
5. Run tests before submitting.
6. Open a **Pull Request** with a clear description.

## Code Style

- **C++20** standard.
- Use **camelCase** for functions, **PascalCase** for classes.
- Prefix private members with `m_`, static members with `s_`.
- Use `spdlog` for logging.
- Keep headers self-contained (include what you use).

## Architecture Guidelines

- **GPU-First:** Prefer compute shaders over CPU loops for geometry operations.
- **Dirty-Bit Cooking:** Always use `markDirty()` when node parameters change.
- **USD Native:** Use OpenUSD for scene data interchange.

## Getting Help

- Open a GitHub Discussion for questions.
- Join our community Discord (link TBD).
