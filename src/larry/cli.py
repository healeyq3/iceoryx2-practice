"""The `larry` command (pyproject.toml [project.scripts]).

    larry sim    CONFIG [-O OVERLAY]... [--until S] [--local] [--show NODE]... [--record DIR]
    larry real   CONFIG [-O OVERLAY]... [--duration S] [--show NODE]... [--record DIR]
    larry replay DIR [--set NODE.PARAM=VALUE]...
    larry check  BASE [-O OVERLAY]... [-o ARTIFACT]
    larry gen    [--check]       regenerate larry.messages (idl/larry.idl) and the MAVLink dialect

`larry COMMAND --help` shows each command's options. Each command is the
`main` of one module: sim and real larry.runtime.launch, replay
larry.record.replay, check larry.system.config, gen larry.idl.generator and
larry.mavlink.gen. Modules are imported only for the command that runs.
"""

import sys


def main(argv: list[str] | None = None) -> None:
    """Dispatch `larry COMMAND ...` to the command's module (see the module docstring).

    `argv` defaults to `sys.argv[1:]`; tests pass their own.
    """
    args = sys.argv[1:] if argv is None else argv
    if not args or args[0] in ("-h", "--help"):
        print(__doc__)
        return
    command, rest = args[0], args[1:]
    match command:
        case "sim" | "real":
            from larry.runtime import launch

            launch.main([command, *rest])
        case "replay":
            from larry.record import replay

            replay.main(rest)
        case "check":
            from larry.system import config

            config.main(rest)
        case "gen":
            from larry.idl import generator
            from larry.mavlink import gen

            check = ["--check"] if rest == ["--check"] else []
            if rest and not check:
                sys.exit("usage: larry gen [--check]")
            generator.main(check)
            gen.main(check)
        case _:
            sys.exit(f"unknown command {command!r}; see `larry --help`")


if __name__ == "__main__":
    main()
