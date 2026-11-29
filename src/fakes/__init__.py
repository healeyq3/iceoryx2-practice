"""Test doubles for the world outside the mission unit (docs/about-larry.md §7).

Not part of `larry`: larry imports this package only when a config asks for
it (`node_packages = ["fakes.nodes"]`, allowlisted in larry.system.config).

- `fakes.nodes`: nodes for the sim world, the fake control unit, the fake
  operator, and the link model (kinds `fake.*`).
- `fakes.noise`: seeded noise as a pure function of (seed, stream, time).
"""
