# Order lists

| List | For | State, December 2026 |
| --- | --- | --- |
| [`rig.md`](rig.md), and for a spreadsheet [`rig.csv`](rig.csv) | The [motor rig](../docs/guide/02-order-the-rig.md) | Complete. Nobody has ordered it yet |
| Stand, first leg, head, robot | | Not written yet. Order nothing for them |
| [The stages and their costs](../docs/steps.md) | All nine stages of the robot | Estimates to plan with, not a list to order from |

## Use a list

1. Read the chapter that belongs to it first. It says what to ask before you pay, and what can wait.
2. **Buy what you like, if it does everything that stands after "Must".** The link is only one offer that somebody saw.
3. **Look again before you pay.** Links die, and prices change. The words beside a price say how much it is worth:

   | Word | Where the price comes from |
   | --- | --- |
   | read | A shop's price on the day that stands beside it. In most cases it stood in a search result, not on the shop's own page |
   | records | From this project's notes, made on that day |
   | estimated | Nobody has seen a price. It is what such a part usually costs |

4. **Tick off in the spreadsheet.** `rig.csv` has empty columns "ordered" and "arrived". Its text is UTF-8, with commas
   between the columns. In Excel take Data, From Text/CSV, and choose UTF-8 as file origin. In LibreOffice choose UTF-8
   and the comma. In Google Sheets take File, Import.

## Report a link or a price

A dead link, a wrong price, a part that is sold out, a better source? Open the form **"Part no longer available"** under
[New issue](https://github.com/mesozoic-labs/triceratops-robot/issues/new/choose). It asks for the ID of the part, the
shop, the country and the day.

If you know another part that does the same, go through what stands after "Must", point by point. **For fuses,
contactor, red button, clamp and supplies** add the link to the maker's data sheet: they protect people.

## Repair it yourself

**No quantity and no price is written twice.** The lists are put together from these files:

| You want to change | Edit | Then run |
| --- | --- | --- |
| Price or link of a mechanical part | [`cad/rig/prices.yaml`](../cad/rig/prices.yaml) | A, C, D |
| Price, link, number or "Must" of an electronic part | [`electrical/rig/bill.yaml`](../electrical/rig/bill.yaml) | B, E, A, C, D |
| How many mechanical parts, which screws, a plate | [`cad/rig/model.py`](../cad/rig/model.py) | A, C, D |
| Kind of shop, other shops, "Must" of a mechanical part | [`catalog.yaml`](catalog.yaml) | C |
| What a later stage of the robot costs | [`steps.yaml`](steps.yaml) | D |
| A sentence around the tables | [`rig.md`](rig.md) | nothing |

```bash
python -m cad.rig.build                 # A: needs the CAD packages
python -m electrical.rig.generate       # B
python -m parts.build_lists             # C
python -m parts.steps                   # D: the costs of all stages, and the same for programs in steps.json
python -m electrical.generate           # E: the box of the leg, which takes many parts over from the rig
```

[Contributing](../CONTRIBUTING.md#change-something) says how to install what they need. Program A writes the sums into
[`cad/rig/README.md`](../cad/rig/README.md#prices), and program C compares its own with them.

**Program C checks this first.** When something is wrong, it says what, and writes nothing. With `--check` behind it, it
never writes.

- No line orders less than the rig needs, and no part stands in two lines.
- The sums are those that the CAD programs and the electronics calculate. With tax and shipping the likely one stays
  below $3,000.
- Every part that chapters 4, 5 and 7 name is on the list, and every line of the list is used in a chapter.

## Add a list

For the stand, the leg, the head or the whole robot:

1. Give it an entry in `STAGES` in [`build_lists.py`](build_lists.py): where its bill, its prices, its list of made
   parts and its chapters are. What it does not have, stays out.
2. Put its parts into [`catalog.yaml`](catalog.yaml). A part that is there already needs nothing.
3. Write `parts/<name>.md`. Where a table should be, write two marker comments as in [`rig.md`](rig.md). The names of
   the tables stand under `BLOCKS` in the program.
4. Run program C. It lists what is still missing.

[`pictures.py`](pictures.py) draws the plates from their DXF files, [`test_parts.py`](test_parts.py) tests all of this
(`python -m pytest parts`).
