# uiLib - known limitations

The simulator's GUI library (`sim/src/main/java/pl/siarko/sketch/uiLib`). The user's rule (2026-10-25): a limitation
found while building the app is written down here and fixed in the library itself - no workaround in the app code.
Each entry: what, where, how it shows, the fix (planned / done).

| Id | Limitation | Where | How it shows | Fix |
|---|---|---|---|---|
| U1 | A label's text is wrapped to the width, but every line is drawn even past the label's height - no clipping, no ellipsis | `element/Label.draw`, `style/TextAlign.calculatePosition` (`textHeight` limited, the lines are not) | the IMU status line wraps into the line under it (2026-10-25 screenshot: "IMU tilt ... levelled (auto)" over "menu 6ms imu 0") | done 2026-10-25: only the lines that fit the height (at least one), the last ends with "..." within the width (`TextAlign.layoutLines`, `TextLayoutTest`) - Label, Button, Input's placeholder |
| U2 | A child's size is fixed in the XML (px or %) or takes the rest - no size from the content | `container/FlatContainer` | a two-line text needs its row sized by hand; a status line can't grow when it needs a second line | open: the stats panel (2026-10-25) sizes its two-line rows by hand (32 px) - a size from the content would let a row grow only when it needs a second line |
| U3 | Elements created from the XML only from the `uiLib.element` package (`GUI.CLASS_PATH + "element." + type`) | `serialization/xmlConverters/element/ElementConverter` | an app-specific element (a chart of robot data) can't be declared in `gui.xml` without moving it into the library | not needed so far: the new elements are generic (Icon, Chart in `uiLib.element`); a registry of extra element packages if an app-specific one is ever needed |
| U4 | No images / icons - text and rectangles only | `element/*` | the panel's values have no icons | done 2026-10-25: `element/Icon` - a vector shape by name (`<name>`), drawn in the text colour into the largest centred square; the app registers the shapes (`Icon.register`) |
| U5 | No scrolling container: what does not fit the view is cut off | `container/*`, `view/View` | the left panel's controls + statistics must fit the window's height | open - only if the stats panel doesn't fit (collapsible sections first) |
| U6 | The text wrapped character by character - a line broke inside a word | `style/TextAlign.breakText` | "levelled (auto)" -> "levelled" / "(auto)" only by chance | done 2026-10-25: at the last space that fits; a word longer than the width inside it |
| U7 | No chart / plot element | `element/*` | the stats panel's tick / CPU / memory / battery charts | done 2026-10-25: `element/Chart` - series in ring buffers (no allocation per point), a time window (`<window>` ms, the right edge the newest point or `setNow`), fixed or automatic range (`<min>` / `<max>`, `minSpan`), reference lines, a header with the title and a value text, a gap breaks the line (`ChartTest`) |
