// A drone in a picture and a few lines, from its report (config/describe.py): on its sheet, and while a new one is made (new-drone.js).
import { weight } from "./panels.js";
import { esc } from "./shared.js";
import { HOW, S } from "./settings.js";

// The picture from above, in metres. of: what fills it, half its width; rods: those of the cage
export function quad(arm, prop, { of = arm / Math.SQRT2 + prop, rods = null } = {}) {
  const a = arm / Math.SQRT2, v = 1.05 * of, corners = [[1, 1], [-1, 1], [-1, -1], [1, -1]];
  return `<svg class="quad" viewBox="${-v} ${-v} ${2 * v} ${2 * v}" aria-hidden="true">${rods ? `<path class="cagebox" d="${rods}"/>` : ""}<path class="arm" d="${corners.map(([x, y]) => `M0 0L${x * a} ${y * a}`).join("")}"/>${
    corners.map(([x, y]) => `<circle class="disc" cx="${x * a}" cy="${y * a}" r="${prop}"/>`).join("")}<rect class="hub" x="${-0.2 * arm}" y="${-0.28 * arm}" width="${0.4 * arm}" height="${0.56 * arm}" rx="${0.08 * arm}"/></svg>`;
}
const cm = (m) => (m < 0.1 ? `${+(100 * m).toPrecision(2)} cm` : `${Math.round(100 * m)} cm`);

// The cage of the plan from above, for a drone `length` times as large as the Crazyflie: {rods, half, wide}, when all modules have the same
function cage(length) {
  const kinds = S.pv ? [...new Map(S.pv.missions.flatMap((m) => Object.values(m.types)).map((t) => [t.name, t])).values()] : [], t = kinds[0];
  if (kinds.length !== 1 || !t.rods.length) return null;
  const k = length / S.pv.length / t.scale, xs = t.rods.flat().map((p) => p[0] * k);
  const lines = new Set(t.rods.map((r) => r.map(([x, y]) => `${+(x * k).toFixed(4)} ${+(-y * k).toFixed(4)}`).sort()).filter(([a, b]) => a !== b).map((r) => `M${r.join("L")}`));
  return { rods: [...lines].join(""), half: Math.max(...t.rods.flat().flatMap(([x, y]) => [Math.abs(x) * k, Math.abs(y) * k])), wide: Math.max(...xs) - Math.min(...xs) };
}

// Picture, name and size. soon: this drone does not fly yet
export function head(r, { name = r.name, arm = null, prop = null, soon = false, more = "" } = {}) {
  const c = cage(r.length), at = (n) => r.values.find((v) => v.name === n).value; arm ??= at("drone_arm"); prop ??= at("prop_radius"); const reach = arm / Math.SQRT2 + prop;
  return `<div class="dpic">${quad(arm, prop, c ? { of: Math.max(c.half, reach), rods: c.rods } : {})}</div><div><h3>${esc(name)}</h3><p>${cm(2 * reach)} from tip to tip.${c ? ` Its cage ${soon ? "will be" : "is"} ${cm(c.wide)} wide.` : ""}</p>${more}</div>`;
}
// What it weighs and what it can push stand below each other, each in its own words: one is easily taken for the other
export function facts(r) {
  const f = r.facts, guess = r.values.find((v) => v.name === "rotor_max_thrust").how === "estimated", says = (n) => r.claims.find((c) => c.name === n), time = says("hover_time"), load = says("payload");
  const rows = [["Weighs", weight(f.mass_kg), "with its battery"], ["Pushes", `up to ${weight(f.mass_kg * f.thrust_to_weight)}`, `${f.thrust_to_weight.toFixed(1)} times its weight${guess ? ", a guess" : ""}`], ...(load ? [["Carries", `${load.maker} ${load.unit}`, "says the maker"]] : []),
    ["Hovers at", `${Math.round(100 * f.hover_throttle)} % throttle`, `${f.hover_rpm.toLocaleString("en-GB")} RPM`], ["Stays up", f.hover_min < 1 ? "under a minute" : `${Math.round(f.hover_min)} min`, time ? `the maker says ${time.maker}` : ""]];
  return rows.map(([a, b, small]) => `<dt>${a}</dt><dd>${b}${small ? ` <small>${esc(small)}</small>` : ""}</dd>`).join("");
}
export const odd = (r) => r.notes.map((t) => `<p class="dnote"><i></i><span>${esc(t)}</span></p>`).join("");
// Are the numbers good enough? First what decides a flight, then the estimates and what the test of these numbers said, then all of them in a bar
const CORE = [["maker", "comes from the maker", "come from the maker"], ["worked", "follows from published numbers", "follow from published numbers"], ["typed", "is as you typed it", "are as you typed them"],
  ["partly", "is partly an estimate", "are partly estimates"], ["estimate", "is an estimate", "are estimates"]];
const BIG = ["drone_mass", "drone_arm", "prop_radius", "battery_cells", "battery_capacity_mah", "motor_thrust_coeffs", "rotor_max_thrust"];             // the first sentence is about them
const KIND = [["given", "from the maker or a measurement"], ["computed", "worked out from those"], ["estimated", "estimated"], ["copied", "the same for every drone"]];
const list = (l) => (l.length > 1 ? `${l.slice(0, -1).join(", ")} and ${l.at(-1)}` : l[0]), first = (s) => s.slice(0, 1).toUpperCase() + s.slice(1);
export const guessed = (r) => r.values.filter((v) => v.how === "estimated" && !v.ideal).map((v) => v.name);
function verdict(guesses, test) {                                           // the test flies the estimates smaller and larger, but not a yes or no
  const names = new Set(test.estimates.flatMap((e) => e.names ?? [e.name])), flown = guesses.filter((n) => names.has(n)).length, decides = test.estimates.filter((e) => e.matters);
  if (decides.length) return `The test found what decides whether two dock: ${list(decides.map((e) => e.label))}.`;
  if (flown < guesses.length) return flown ? `None of the ${flown} that were flown much smaller and much larger decides whether two dock.` : "";
  return guesses.length > 1 ? "None of them decides whether two dock: each was flown much smaller and much larger too." : "It does not decide whether two dock: it was flown much smaller and much larger too.";
}
export function sure(r, { button = "", test = null } = {}) {
  const says = CORE.map(([state, one, many]) => [Object.keys(r.core).filter((k) => r.core[k] === state).map((k) => `the ${k}`), one, many]).filter(([l]) => l.length).map(([l, one, many]) => `${list(l)} ${l.length > 1 ? many : one}`);
  const doubt = Object.values(r.core).some((x) => x === "partly" || x === "estimate"), guesses = guessed(r).filter((x) => !BIG.includes(x)), n = guesses.length;
  return `<h4>How sure the numbers are</h4><p><b>What decides a flight is ${doubt ? "mostly " : ""}known.</b> ${first(says.join(", "))}.</p>
    ${n ? `<p>${n} smaller number${n > 1 ? "s are" : " is"} ${n > 1 ? "estimates" : "an estimate"}. ${test?.estimates?.length ? verdict(guesses, test) : button ? "The test shows whether one of them matters." : ""} ${button}</p>` : ""}
    <div class="mix" aria-hidden="true">${KIND.filter(([k]) => r.counts[k]).map(([k]) => `<i style="--c:var(${HOW[k]});flex:${r.counts[k]}"></i>`).join("")}</div>
    <ul>${KIND.filter(([k]) => r.counts[k]).map(([k, text]) => `<li class="trust"><i style="--c:var(${HOW[k]})"></i>${r.counts[k]} ${text}</li>`).join("")}</ul>`;
}

// Its numbers in groups, the first one open
export const PARTS = [["Size and weight", ["drone_mass", "drone_arm", "prop_radius", "rotor_max_thrust", "drone_inertia", "body_radius", "body_height"]],
  ["Motors", ["rotor_kf", "rotor_km", "motor_thrust_coeffs", "motor_power_coeffs", "motor_tau_rise", "motor_fall_coeff", "motor_slew_max", "rotor_inertia_jr", "imbalance_mue", "pwm_v_nominal", "pwm_battery_compensation", "pwm_bits"]],
  ["Battery", ["battery_cells", "battery_capacity_mah", "battery_r0", "battery_r1", "battery_tau1", "battery_idle_current"]],
  ["Air", ["aero_rotor_drag_kd", "aero_blade_slope", "aero_flap_k", "ground_spacing", "jet_length", "drag_frame_cd", "drag_frame_area", "fitted_ground", "fitted_drag", "fitted_downwash"]],
  ["Motion sensor", /^imu_/], ["Differences between drones", /^(spread_|motor_noise_)/]];
export const numbers = (names) => (Array.isArray(names) ? names : S.order.filter((n) => S.F.get(n).drone && names.test(n)));
