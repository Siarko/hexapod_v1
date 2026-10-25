# uiLib - known limitations

The simulator's GUI library (`sim/src/main/java/pl/siarko/sketch/uiLib`). The user's rule (2026-10-25): a limitation
found while building the app is written down here and fixed in the library itself - no workaround in the app code.
Each entry: what, where, how it shows, the fix (planned / done).

| Id | Limitation | Where | How it shows | Fix |
|---|---|---|---|---|
| U1 | A label's text is wrapped to the width, but every line is drawn even past the label's height - no clipping, no ellipsis | `element/Label.draw`, `style/TextAlign.calculatePosition` (`textHeight` limited, the lines are not) | the IMU status line wraps into the line under it (2026-10-25 screenshot: "IMU tilt ... levelled (auto)" over "menu 6ms imu 0") | done 2026-10-25: only the lines that fit the height (at least one), the last ends with "..." within the width (`TextAlign.layoutLines`, `TextLayoutTest`) - Label, Button, Input's placeholder |
| U2 | A child's size is fixed in the XML (px or %) or takes the rest - no size from the content | `container/FlatContainer` | a two-line text needs its row sized by hand; a status line can't grow when it needs a second line | planned with the stats panel: rows sized by the content where needed (or the panel draws its own rows) |
| U3 | Elements created from the XML only from the `uiLib.element` package (`GUI.CLASS_PATH + "element." + type`) | `serialization/xmlConverters/element/ElementConverter` | an app-specific element (a chart of robot data) can't be declared in `gui.xml` without moving it into the library | planned: generic elements (Chart, Icon) in the library; or a registry of extra element packages |
| U4 | No images / icons - text and rectangles only | `element/*` | the panel's values have no icons | planned: an Icon element drawing small vector icons (shapes by name, the set registered by the app) |
| U5 | No scrolling container: what does not fit the view is cut off | `container/*`, `view/View` | the left panel's controls + statistics must fit the window's height | open - only if the stats panel doesn't fit (collapsible sections first) |
| U6 | The text wrapped character by character - a line broke inside a word | `style/TextAlign.breakText` | "levelled (auto)" -> "levelled" / "(auto)" only by chance | done 2026-10-25: at the last space that fits; a word longer than the width inside it |
