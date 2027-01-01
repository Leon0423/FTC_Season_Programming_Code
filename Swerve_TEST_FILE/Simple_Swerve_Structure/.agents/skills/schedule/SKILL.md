---
name: schedule
description: Reads .noodle/mise.json and writes .noodle/orders-next.json from the open backlog items.
schedule: "When orders are empty or after backlog changes"
---

# Schedule

1. Read `.noodle/mise.json`. The backlog is in it.
2. Run `noodle schema orders` if you need the exact format.
3. Write `.noodle/orders-next.json`: one order per open backlog item, each with a single execute stage.

```json
{
  "orders": [
    {
      "id": "1",
      "title": "backlog item title",
      "rationale": "open backlog item",
      "stages": [{ "do": "execute", "prompt": "full task text" }]
    }
  ]
}
```

Skip items whose status is done. If none are open, write `{"orders": []}`. Do not implement anything yourself.
