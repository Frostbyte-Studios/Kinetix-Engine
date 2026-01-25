---
name: Core Engineering Principles
description: Strict guidelines for coding and research to ensure high-quality, production-ready implementation.
---

# Core Engineering Principles

## 1. No Placeholders or Fake Code
- Never use `// TODO: Implement actual logic` in production code.
- If a feature is not ready, implement a robust shell or an error-throwing branch, or do not commit the code.
- Every function must perform its intended operation correctly as per the current engineering understanding.

## 2. Research First
- Before implementing any complex algorithm (e.g., GPU compute shaders, physics integration):
  - Perform a deep search into industry standards (e.g., SideFX papers, GPU Gems).
  - Verify mathematical correctness.
  - Review the existing codebase to ensure architectural compatibility.

## 3. GPU-Native Performance
- Kinetix is a GPU-native framework. 
- Favor Vulkan Compute (SPIR-V) over CPU loops for heavy data processing.
- Minimize CPU-GPU synchronization points to maintain high frame rates.

## 4. Documentation and Traceability
- Maintain a clear `task.md` and `implementation_plan.md`.
- Use `gap_analysis.md` to track missing features versus the final goal.

## 5. Minimal and Consistent Commenting
- Follow the existing comment pattern: stay minimal and avoid excessive explanatory text.
- Do not use "Pass X:" or numbering in comments unless absolutely necessary for external specifications.
- Use direct, active-voice descriptions (e.g., `// Bindings: 0(H)` instead of `// This is the binding for the heightmap`).
- Avoid "placeholder" or "fake" terminology in comments; state the current state of logic directly.
