# Swerve Path Editor

Open `index.html` directly in a modern browser.  The editor is self-contained
(`editor.js` is loaded locally) and does not need a web server or network access.

- Drag red endpoints and orange Bézier control points on the field.
- Select the heading mode and velocity constraints for each segment.
- Add named distance events for mechanism actions.
- Download the editable JSON, load it back through the JSON box or a file, and
  copy the generated `PathSequence` Java.

The editor uses the same coordinate convention as the robot code: `+X` is
forward, `+Y` is left, and positive heading is counter-clockwise.  The canvas
uses inches; Java output uses metres and radians.
The exported JSON is canonical JSON v2: distances are inches, headings are
degrees, velocities are m/s, and event distances are global path distances.
The editor validates segment connectivity, arc-length samples, robot footprint,
and export blockers before allowing playback or Java copying.
