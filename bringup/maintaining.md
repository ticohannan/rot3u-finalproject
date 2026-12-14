# Maintaining the bring-up guide

**Guide version:** 0.1.0 · **Updated:** 2026-11-22 · [Master flow chart](README.md)

The guide is a living document: it changes whenever a stage is run on an arm, a program gets a new
version, or a reader gets stuck. These rules keep it honest while it changes.

## 1. What the guide must do

| ID | Requirement | Checked by |
| --- | --- | --- |
| BU-1 | One master flow chart shows every stage, what each hands to the next, and the ways back | Reading; `check_guide.py` checks every stage in the chart has a page |
| BU-2 | Each stage assumes only what earlier stages produced on the same arm | Review of the "You start with" part |
| BU-3 | Every stage page has the same parts in the same order (README section 3) | `check_guide.py` |
| BU-4 | Any program a page names appears in `code-versions.md` with its location, version, pinned commit and what has been run; the version matches the source | `check_guide.py` |
| BU-5 | Any program a page names comes with directions on that page: how to get it, start it, what to type, what should appear | Review |
| BU-6 | Numbers about a real arm carry their method and date, and sit under "Example", apart from the directions | Review |
| BU-7 | Every link to a file in the repository works; every figure can be redrawn by `figures/make_figures.py` | `check_guide.py` |
| BU-8 | The reader is assumed to be new to all of it: terms are explained at first use and listed in the glossary | Review |

## 2. Versions

One version number for the whole guide, in `README.md`'s header and repeated on every page.

| Change | Bump | Example |
| --- | --- | --- |
| Wording, a clearer step, a fixed link, a new example number | Patch (0.1.0 → 0.1.1) | A troubleshooting row added |
| A stage's steps change; a program version in `code-versions.md` changes; a figure or worksheet is added; a gap is closed | Minor (0.1.0 → 0.2.0) | Stage 4 rewritten after `servo_tester` v3.0 runs on an arm |
| The stage list or the master flow chart changes shape | Major (0.x → 1.0) | A stage is split or added |

Every bump gets a row in `bringup/CHANGELOG.md` and one in the repository's `CHANGELOG.md`.

## 3. When a program changes

1. Change the program by the repository's rules (`CONTRIBUTING.md`: design document, code, tests).
2. Update its row in `code-versions.md`: version and "what has been run". The pinned commit is the
   commit that holds the new version.
3. Update the "Code used" table and the steps of every stage page listed in that row's Stages column.
4. Run the check (section 5). It fails while the table and the source disagree.

## 4. When a stage is run on an arm

1. Change the status words where they appear: "NOT YET RUN ON HARDWARE" becomes "run on <arm>,
   <date>". Say only what was run.
2. Fix every step that did not go as written. Add what went wrong to "If it goes wrong".
3. Close or reword the gap in `code-versions.md` section 3. Gap IDs are never reused.
4. Put the arm's numbers under "Example", with method and date.

## 5. The check

```
python bringup/tools/check_guide.py
```

It needs only Python. It checks that: every page carries the guide's version; every stage page has
the required parts in order; every relative link and image points at a file that exists; every row
of `code-versions.md` for this repository names a file that exists and a version that matches the
source; every program row is used by the stage pages its Stages column lists; every flow chart block
is fenced correctly. With numpy and matplotlib installed it also redraws the figures into a temporary
folder and reports any figure file that the script no longer draws, or draws without it being committed. The repository's test run (`python tests/run_tests.py`) includes it
as `tests/test_bringup.py`.

Flow charts are written in Mermaid, which GitHub draws from the text in the page. To see one before
pushing, paste it into <https://mermaid.live>.

## 6. Figures

All figures come from `figures/make_figures.py` (numpy and matplotlib). Change the script, run it,
and commit the script and the `.svg` files together. Photos, when added, go in `figures/photos/`
with a line in the stage page saying which arm and date.

## 7. Adding a stage

Copy an existing stage page, keep the parts in order, add the stage to the master flow chart and the
stage table in `README.md`, and bump the major version.

## 8. Wording

- Say what has been run: *compiled*, *tested on a PC*, *run on <arm> on <date>*, or *NOT YET RUN ON
  HARDWARE*.
- Directions are for any arm. Numbers from one arm are examples and are labeled with the arm's name.
- North American spelling. Short sentences. A term is explained where it first appears.
