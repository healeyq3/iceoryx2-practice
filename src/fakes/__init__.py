"""Test doubles for the world outside the mission unit (docs/about-larry.md §7).

Not part of `larry`: larry imports this package only when a config asks for
it (`[run] node_packages = ["fakes.nodes"]`, allowlisted in larry.config).

- `fakes.nodes`: step-function nodes (sim world, fake control unit), kinds `fake.*`.
- `fakes.noise`: seeded noise as a pure function of (seed, stream, time).
"""
