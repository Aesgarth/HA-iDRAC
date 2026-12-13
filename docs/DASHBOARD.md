# Generating a Home Assistant Dashboard for HA-iDRAC

[`tools/make_dashboard.py`](../tools/make_dashboard.py) generates a complete Home Assistant dashboard (YAML) for your iDRAC server(s) from your actual entity list.

## What You Get

The generated dashboard creates a view per server with four sections (**Status**, **Temperatures**, **Cooling and power**, and **Hardware health**) built **only from Home Assistant's built-in cards** (`sections`, `grid`, `heading`, `tile`, `gauge`, `history-graph`, and `entities`), so no HACS or custom cards are needed.

## Step 1: List Your Entities

In Home Assistant, open **Developer Tools > Template**, paste the following template, and copy the output into a text file named `entities.txt`:

```jinja2
{% for s in states if 'idrac' in s.entity_id %}{{ s.entity_id }}
{% endfor %}
```

## Step 2: Run the Generator

Run [`tools/make_dashboard.py`](../tools/make_dashboard.py) on `entities.txt`:

```bash
python tools/make_dashboard.py entities.txt --shutdown --server=idrac_<alias> > idrac_dashboard.yaml
```

### CLI Options

* `--server=idrac_<alias>` (optional, repeatable): Limits the generated dashboard to the specified server prefix (for example `--server=idrac_r720_test`), which also skips leftover entities from old installs. Omit `--server` to generate a tab for every detected iDRAC server.
* `--shutdown` (optional): Adds a **Shutdown** tile to the **Status** section with a `"Shut down this server?"` confirmation prompt.
* `--title TITLE` (optional, default `"Servers"`): Sets the top-level dashboard title.
* `--hours HOURS` (optional, default `24`, must be `> 0`): History window in hours for the temperature and fan/power `history-graph` cards.
* `--cpu-yellow N` / `--cpu-red N` (optional, defaults `60` / `75`): Yellow and red severity thresholds (°C) for the **Hottest CPU** gauge (`--cpu-yellow` must be `< --cpu-red`).
* `--inlet-yellow N` / `--inlet-red N` (optional, defaults `28` / `35`): Yellow and red severity thresholds (°C) for the **Inlet** gauge (`--inlet-yellow` must be `< --inlet-red`).
* `--exhaust-yellow N` / `--exhaust-red N` (optional, defaults `45` / `55`): Yellow and red severity thresholds (°C) for the **Exhaust** gauge (`--exhaust-yellow` must be `< --exhaust-red`).

Example with custom title, 48-hour history graphs, and tighter CPU thresholds:

```bash
python tools/make_dashboard.py entities.txt --title "Homelab Servers" --hours 48 --cpu-yellow 55 --cpu-red 70 > idrac_dashboard.yaml
```

## Step 3: Import into Home Assistant

1. In Home Assistant, go to **Settings > Dashboards > Add dashboard > New dashboard from scratch**.
2. Open the new dashboard, click the three-dot menu (**⋮**) in the top right > **Edit**, then click the three-dot menu (**⋮**) again > **Raw configuration editor**.
3. Paste the contents of `idrac_dashboard.yaml` and click **Save**.

## Tips

* **Re-run after changes:** Re-run the generator after adding new servers or after an add-on update that introduces new entities (such as per-PSU voltage/current, PSU/fan redundancy, or `last_successful_poll`).
* **Only existing entities are included:** The script inspects `entities.txt` and only adds cards/rows for entities that actually exist on your system.
* **Customizing gauge thresholds:** Pass `--cpu-yellow`/`--cpu-red`, `--inlet-yellow`/`--inlet-red`, or `--exhaust-yellow`/`--exhaust-red` when generating the YAML (each yellow value must be strictly less than its red value), or adjust them later in the Home Assistant UI editor.
