# pendulo-sim

The model Péndulo's control was designed on. Python 3.12 with [uv](https://docs.astral.sh/uv/).

```sh
uv run pendulo report      # the numbers: poles, gains, margins, the test scenarios
uv run pendulo codegen     # firmware/pendulo-params/src/generated.rs and fixtures/*.json
uv run pendulo plots       # docs/images/*.png
uv run pytest              # the tests
```

It reads `../hardware/params.toml` and `../hardware/cad/mass.toml` and nothing else. The maths is
in [`../docs/derivations/`](../docs/derivations/); each test names the equation it checks.
Guide: [`../docs/05-simulate.md`](../docs/05-simulate.md).
