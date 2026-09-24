document.addEventListener("DOMContentLoaded", () => {

    // ============================================================
    //  1. LIVE CLOCK
    // ============================================================
    setInterval(() => {
        const now = new Date();
        document.getElementById("system-time").innerText = now.toTimeString().split(' ')[0];
    }, 1000);

    // ============================================================
    //  2. MIRROR HOLD TIMER (prevents flickering)
    // ============================================================
    let mirrorTimeout = null;
    const MIRROR_HOLD_TIME = 4000;

    // Track previous states for event logging
    let prevState = 'R';
    let prevSubstage = 'NONE';

    // ============================================================
    //  3. COCKPIT UPDATE FUNCTION
    // ============================================================
    function updateCockpit(data) {

        // ── A. Eye Aspect Ratio ──
        const earVal = parseFloat(data.ear).toFixed(2);
        document.getElementById("ear-value").innerText = earVal;

        const earProgress = Math.min(Math.max((earVal / 0.4) * 100, 0), 100);
        const progressEl = document.getElementById("ear-progress");
        progressEl.style.width = `${earProgress}%`;

        if (earVal < 0.22) {
            progressEl.style.backgroundColor = "var(--critical-red)";
        } else if (earVal < 0.28) {
            progressEl.style.backgroundColor = "var(--warning-yellow)";
        } else {
            progressEl.style.backgroundColor = "var(--primary-cyan)";
        }

        // ── B. Speed Gauge ──
        const speed = Math.min(Math.max(Math.round(data.speed), 0), 120);
        document.getElementById("speed-value").innerText = speed;

        const maxOffset = 283;
        const speedOffset = maxOffset - (speed / 120) * maxOffset;
        const speedBar = document.getElementById("speed-bar");
        speedBar.style.strokeDashoffset = speedOffset;

        // ── C. Lane Offset & Confidence ──
        if (data.lateral_offset !== undefined) {
            const offset = Math.round(data.lateral_offset);
            document.getElementById("offset-value").innerText = `${offset}px`;

            // Map offset to a 0-100% bar centered at 50%
            const offsetNorm = Math.min(Math.max(50 + (offset / 3), 5), 95);
            const offsetBar = document.getElementById("offset-progress");
            offsetBar.style.width = `${offsetNorm}%`;

            if (Math.abs(offset) > 80) {
                offsetBar.style.backgroundColor = "var(--critical-red)";
            } else if (Math.abs(offset) > 40) {
                offsetBar.style.backgroundColor = "var(--warning-yellow)";
            } else {
                offsetBar.style.backgroundColor = "var(--primary-cyan)";
            }
        }

        if (data.lane_confidence !== undefined) {
            const conf = Math.round(data.lane_confidence * 100);
            document.getElementById("confidence-value").innerText = `${conf}%`;
            const confBar = document.getElementById("confidence-progress");
            confBar.style.width = `${conf}%`;

            if (conf > 60) {
                confBar.style.backgroundColor = "var(--success-green)";
            } else if (conf > 30) {
                confBar.style.backgroundColor = "var(--warning-yellow)";
            } else {
                confBar.style.backgroundColor = "var(--critical-red)";
            }
        }

        // ── D. State Machine & Alert UI ──
        const stateBadge = document.getElementById("state-badge");
        const alertBanner = document.getElementById("alert-banner");
        const throttleStatus = document.getElementById("throttle-status");
        const brakingStatus = document.getElementById("braking-status");
        const maneuverPanel = document.getElementById("maneuver-panel");

        const state = data.state;
        const systemState = data.system_state || "";
        const substage = data.maneuver_substage || "NONE";

        // ─── NORMAL ───
        if (state === 'R') {
            stateBadge.className = "state-badge state-running";
            stateBadge.innerText = "STATE: NORMAL ('R')";
            alertBanner.classList.add("hidden");
            speedBar.style.stroke = "var(--primary-cyan)";
            throttleStatus.innerText = "100% (NORMAL)";
            throttleStatus.className = "value green";
            brakingStatus.innerText = "INACTIVE";
            brakingStatus.className = "value";
            maneuverPanel.classList.add("hidden");

        // ─── LAYER 1: AUDIO WARNING ───
        } else if (state === 'W') {
            stateBadge.className = "state-badge state-warning";
            stateBadge.innerText = "LAYER 1: AUDIO WARNING ('W')";
            alertBanner.classList.remove("hidden");
            document.getElementById("alert-title").innerText = "⚡ DROWSINESS DETECTED";
            document.getElementById("alert-sub").innerText = "BUZZER ACTIVE — SPEED REDUCED TO 80%";
            speedBar.style.stroke = "var(--warning-yellow)";
            throttleStatus.innerText = "80% (REDUCED)";
            throttleStatus.className = "value yellow";
            brakingStatus.innerText = "LIGHT DECEL";
            brakingStatus.className = "value";
            maneuverPanel.classList.add("hidden");

            if (prevState === 'R') {
                logEvent("Layer 1: Buzzer warning activated", true);
            }

        // ─── LAYER 2: HAZARD WARNING ───
        } else if (state === 'H') {
            stateBadge.className = "state-badge state-warning";
            stateBadge.innerText = "LAYER 2: HAZARD WARNING ('H')";
            alertBanner.classList.remove("hidden");
            document.getElementById("alert-title").innerText = "⚠️ HAZARD WARNING";
            document.getElementById("alert-sub").innerText = "BUZZER + HAZARD LIGHTS — SPEED AT 55%";
            speedBar.style.stroke = "var(--warning-yellow)";
            throttleStatus.innerText = "55% (HAZARD)";
            throttleStatus.className = "value yellow";
            brakingStatus.innerText = "MODERATE DECEL";
            brakingStatus.className = "value";
            maneuverPanel.classList.add("hidden");

            if (prevState === 'W') {
                logEvent("Layer 2: Hazard lights + buzzer escalation", true);
            }

        // ─── LAYER 3: AUTONOMOUS MANEUVER ───
        } else if (state === '<' || state === '>' || state === 'S' || 
                   state === 'Z' || state === 'C' || state === 'P' || state === 'B') {

            // Show maneuver panel for all Stage 3 states
            if (substage !== "NONE") {
                maneuverPanel.classList.remove("hidden");
                updateManeuverSteps(substage);

                // Update pullover direction badge
                const pulloverBadge = document.getElementById("pullover-direction");
                if (data.pullover_dir === "LEFT") {
                    pulloverBadge.innerText = "← PULLING LEFT";
                    pulloverBadge.className = "pullover-badge pull-left";
                } else {
                    pulloverBadge.innerText = "PULLING RIGHT →";
                    pulloverBadge.className = "pullover-badge pull-right";
                }
            }

            if (state === 'B') {
                // AEB Emergency Brake
                stateBadge.className = "state-badge state-braking";
                stateBadge.innerText = "AEB: EMERGENCY BRAKE ('B')";
                alertBanner.classList.remove("hidden");
                document.getElementById("alert-title").innerText = "🛑 EMERGENCY BRAKE";
                document.getElementById("alert-sub").innerText = "OBSTACLE DETECTED — FULL STOP";
                speedBar.style.stroke = "var(--critical-red)";
                throttleStatus.innerText = "0% (CUT OFF)";
                throttleStatus.className = "value red";
                brakingStatus.innerText = "FULL BRAKE";
                brakingStatus.className = "value red";

            } else if (state === '<' || state === '>') {
                // Lane shift
                stateBadge.className = "state-badge state-braking";
                const dir = state === '<' ? 'LEFT' : 'RIGHT';
                stateBadge.innerText = `LAYER 3: LANE SHIFT ${dir}`;
                alertBanner.classList.remove("hidden");
                document.getElementById("alert-title").innerText = "🚗 AUTONOMOUS PULLOVER";
                document.getElementById("alert-sub").innerText = `S-CURVE ACTIVE — SHIFTING ${dir}`;
                speedBar.style.stroke = "var(--critical-red)";
                throttleStatus.innerText = "35% (SHIFT)";
                throttleStatus.className = "value red";
                brakingStatus.innerText = "ACTIVE (DIFFERENTIAL)";
                brakingStatus.className = "value red";

                if (prevState !== '<' && prevState !== '>') {
                    logEvent(`Layer 3: Autonomous ${dir} pullover initiated`, true);
                }

            } else if (state === 'S' || state === 'Z') {
                // Straightening
                stateBadge.className = "state-badge state-aligning";
                stateBadge.innerText = "LAYER 3: STRAIGHTENING";
                alertBanner.classList.remove("hidden");
                document.getElementById("alert-title").innerText = "↔️ COUNTER-STEER";
                document.getElementById("alert-sub").innerText = "ALIGNING PARALLEL TO EDGE";
                speedBar.style.stroke = "var(--warning-yellow)";
                throttleStatus.innerText = "20% (ALIGN)";
                throttleStatus.className = "value yellow";
                brakingStatus.innerText = "COUNTER-STEER";
                brakingStatus.className = "value";

                if (prevSubstage !== "STRAIGHTEN") {
                    logEvent("Straightening: counter-steer active");
                }

            } else if (state === 'C') {
                // Coasting
                stateBadge.className = "state-badge state-aligning";
                stateBadge.innerText = "LAYER 3: COASTING";
                alertBanner.classList.add("hidden");
                speedBar.style.stroke = "var(--success-green)";
                throttleStatus.innerText = "10% (COAST)";
                throttleStatus.className = "value green";
                brakingStatus.innerText = "LIGHT BRAKE";
                brakingStatus.className = "value";

                if (prevSubstage !== "COAST") {
                    logEvent("Coasting: gentle forward crawl to park");
                }

            } else if (state === 'P') {
                // Parked
                stateBadge.className = "state-badge state-running";
                stateBadge.innerText = "✅ SECURELY PARKED ('P')";
                alertBanner.classList.add("hidden");
                speedBar.style.stroke = "var(--success-green)";
                throttleStatus.innerText = "0% (PARKED)";
                throttleStatus.className = "value green";
                brakingStatus.innerText = "FULL LOCK";
                brakingStatus.className = "value green";

                if (prevSubstage === "COAST") {
                    logEvent("✅ Vehicle safely parked at road edge", false);
                }
            }
        }

        // ── E. Floating Side Mirrors ──
        const leftMirror = document.getElementById('left-mirror');
        const rightMirror = document.getElementById('right-mirror');
        const laneState = data.lane_state || "NORMAL";

        if (laneState === "LANE_CHANGE_LEFT" || laneState === "STRAIGHTENING") {
            leftMirror.classList.add('active-left');
            rightMirror.classList.remove('active-right');
            resetMirrorTimeout(leftMirror, rightMirror);
        } else if (laneState === "LANE_CHANGE_RIGHT" || laneState === "STRAIGHTENING") {
            rightMirror.classList.add('active-right');
            leftMirror.classList.remove('active-left');
            resetMirrorTimeout(leftMirror, rightMirror);
        }

        // Save previous state for change detection
        prevState = state;
        prevSubstage = substage;
    }

    // ============================================================
    //  4. MANEUVER STEP TRACKER
    // ============================================================
    function updateManeuverSteps(substage) {
        const steps = ['shift', 'straighten', 'coast', 'parked'];
        const stageOrder = { 'SHIFT': 0, 'STRAIGHTEN': 1, 'COAST': 2, 'PARKED': 3 };
        const currentIdx = stageOrder[substage] !== undefined ? stageOrder[substage] : -1;

        steps.forEach((step, idx) => {
            const el = document.getElementById(`step-${step}`);
            if (!el) return;

            el.classList.remove('step-done', 'step-active', 'step-pending');
            if (idx < currentIdx) {
                el.classList.add('step-done');
            } else if (idx === currentIdx) {
                el.classList.add('step-active');
            } else {
                el.classList.add('step-pending');
            }
        });
    }

    // ============================================================
    //  5. MIRROR TIMEOUT (debounced close)
    // ============================================================
    function resetMirrorTimeout(left, right) {
        clearTimeout(mirrorTimeout);
        mirrorTimeout = setTimeout(() => {
            left.classList.remove('active-left');
            right.classList.remove('active-right');
        }, MIRROR_HOLD_TIME);
    }

    // ============================================================
    //  6. EVENT LOGGING
    // ============================================================
    function logEvent(message, isAlert = false) {
        const list = document.getElementById("event-list");
        const time = new Date().toTimeString().split(' ')[0];
        const li = document.createElement("li");

        const textColor = isAlert ? 'color: var(--critical-red); font-weight: bold;' : '';
        li.innerHTML = `<span class="log-time">[${time}]</span> <span style="${textColor}">${message}</span>`;
        list.prepend(li);

        if (list.children.length > 20) {
            list.removeChild(list.lastChild);
        }
    }

    // ============================================================
    //  7. BACKEND SSE CONNECTION
    // ============================================================
    const eventSource = new EventSource('/telemetry');

    eventSource.onmessage = function(event) {
        try {
            const data = JSON.parse(event.data);
            updateCockpit(data);
        } catch (e) {
            console.error("Failed to parse telemetry JSON", e);
        }
    };

    // ============================================================
    //  8. FALLBACK SIMULATION (UI Demo when backend is offline)
    // ============================================================
    eventSource.onerror = function() {
        console.warn("Backend disconnected. Running in UI Demo mode.");
        eventSource.close();

        let simSpeed = 80;
        let tick = 0;
        let simState = 'R';
        let simSubstage = 'NONE';
        let simLaneState = "CENTER_LANE";

        setInterval(() => {
            tick++;

            // Simulate the 3-layer sequence
            if (tick < 8) {
                simState = 'R';
                simSpeed = 80;
                simLaneState = "CENTER_LANE";
                simSubstage = "NONE";
            } else if (tick < 14) {
                simState = 'W';
                simSpeed = 65;
                simSubstage = "NONE";
            } else if (tick < 20) {
                simState = 'H';
                simSpeed = 45;
                simSubstage = "NONE";
            } else if (tick < 28) {
                simState = '<';
                simSpeed = 35;
                simLaneState = "LANE_CHANGE_LEFT";
                simSubstage = "SHIFT";
            } else if (tick < 33) {
                simState = 'S';
                simSpeed = 20;
                simLaneState = "STRAIGHTENING";
                simSubstage = "STRAIGHTEN";
            } else if (tick < 39) {
                simState = 'C';
                simSpeed = 10;
                simLaneState = "SHOULDER_CRAWL";
                simSubstage = "COAST";
            } else if (tick < 48) {
                simState = 'P';
                simSpeed = 0;
                simLaneState = "SECURED_AT_EDGE";
                simSubstage = "PARKED";
            } else {
                tick = 0; // Loop demo
            }

            updateCockpit({
                ear: (0.18 + Math.random() * 0.18).toFixed(2),
                speed: simSpeed,
                state: simState,
                system_state: simState === 'R' ? 'NORMAL' : 'ACTIVE',
                lane_state: simLaneState,
                obstacle: false,
                pullover_dir: "LEFT",
                lateral_offset: tick > 20 ? -(80 - tick * 2) : 0,
                lane_confidence: tick > 5 ? 0.85 : 0.3,
                maneuver_substage: simSubstage
            });
        }, 1000);
    };
});