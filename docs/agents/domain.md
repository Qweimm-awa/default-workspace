# Domain Docs

How the engineering skills should consume this repo's domain documentation when exploring the codebase.

**Layout: single-context.** This repo has one shared domain context: a single `GLOSSARY.md` at the repo root, plus architectural decisions under `docs/adr/`. There is no `GLOSSARY-MAP.md` and no per-subproject glossary — those are only introduced if the repo later splits into genuinely separate contexts.

## Before exploring, read these

- **`GLOSSARY.md`** at the repo root (the single shared glossary for this repo).
- **`docs/adr/`**: read ADRs that touch the area you're about to work in.

If either doesn't exist, **proceed silently**. Don't flag their absence; don't suggest creating them upfront. The `/domain-modeling` skill (reached via `/grill-with-docs` and `/improve-codebase-architecture`) creates them lazily when terms or decisions actually get resolved.

## File structure

Single-context repo (this repo):

```
/
├── GLOSSARY.md
├── docs/adr/
│   ├── 0001-event-sourced-orders.md
│   └── 0002-postgres-for-write-model.md
└── <code>
```

Multi-context layout (a root `GLOSSARY-MAP.md` pointing at per-context `GLOSSARY.md` files) is **not** used here. Do not create `GLOSSARY-MAP.md` or subproject glossaries during setup; only revisit this if the repo actually becomes multi-context.

## Use the glossary's vocabulary

When your output names a domain concept (in an issue title, a refactor proposal, a hypothesis, a test name), use the term as defined in `GLOSSARY.md`. Don't drift to synonyms the glossary explicitly avoids.

If the concept you need isn't in the glossary yet, that's a signal: either you're inventing language the project doesn't use (reconsider) or there's a real gap (note it for `/domain-modeling`).

## Flag ADR conflicts

If your output contradicts an existing ADR, surface it explicitly rather than silently overriding:

> _Contradicts ADR-0007 (event-sourced orders), but worth reopening because…_
