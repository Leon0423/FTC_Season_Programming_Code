package org.firstinspires.ftc.teamcode.pathing;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;

/** One-shot, distance-based event scheduler for a path run. */
public final class PathEventScheduler {
    private final List<PathEvent> events;
    private int nextEventIndex;

    public PathEventScheduler(List<PathEvent> events) {
        List<PathEvent> copy = new ArrayList<>();
        if (events != null) {
            copy.addAll(events);
        }
        copy.sort(Comparator.comparingDouble(PathEvent::getDistanceMeters));
        this.events = Collections.unmodifiableList(copy);
    }

    public void reset() {
        nextEventIndex = 0;
    }

    public void update(double distanceMeters, PathEventListener listener) {
        if (listener == null || !Double.isFinite(distanceMeters)) {
            return;
        }
        while (nextEventIndex < events.size()
                && distanceMeters >= events.get(nextEventIndex).getDistanceMeters()) {
            listener.onEvent(events.get(nextEventIndex));
            nextEventIndex++;
        }
    }

    /**
     * Fire every event not yet fired. Called when a path completes normally,
     * so an event placed at or past the path's (approximate) total length is
     * not silently dropped.
     */
    public void fireRemaining(PathEventListener listener) {
        if (listener == null) {
            return;
        }
        while (nextEventIndex < events.size()) {
            listener.onEvent(events.get(nextEventIndex));
            nextEventIndex++;
        }
    }

    public List<PathEvent> getEvents() {
        return events;
    }
}
