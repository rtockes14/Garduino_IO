// The Garduino's own web page, served at http://garduino.local (or the
// Garduino's IP address). It is a single self-contained file, with no
// internet needed, that talks to the /api/... handlers in the firmware.
#pragma once
#include <pgmspace.h>

const char SCHEDULE_PAGE[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Garduino</title>
<style>
  :root { --ink: #eaf6ff; --dim: #8fa3b3; --bg: #000; --card: #0b1117; --line: #2a3a47; --bad: #ff8a80; }
  * { box-sizing: border-box; }
  body { margin: 0; background: var(--bg); color: var(--ink); font: 16px/1.4 system-ui, -apple-system, "Segoe UI", Roboto, sans-serif; }
  main { max-width: 760px; margin: 0 auto; padding: 16px; }
  header { display: flex; justify-content: space-between; align-items: baseline; margin-bottom: 16px; }
  h1 { font: bold 1.6rem "DejaVu Sans Mono", Menlo, Consolas, monospace; letter-spacing: 2px; margin: 0; text-transform: uppercase; }
  h2 { font-size: 1.05rem; text-transform: uppercase; letter-spacing: 1px; color: var(--dim); margin: 28px 0 10px; }
  #clock { color: var(--dim); font-family: "DejaVu Sans Mono", Menlo, Consolas, monospace; }
  .plants { display: grid; grid-template-columns: repeat(auto-fit, minmax(220px, 1fr)); gap: 12px; }
  .card { background: var(--card); border: 2px solid var(--line); border-radius: 12px; padding: 14px; }
  .plant .name { font-weight: bold; font-size: 1.1rem; overflow: hidden; text-overflow: ellipsis; white-space: nowrap; }
  .plant .state { font: bold 1.8rem "DejaVu Sans Mono", Menlo, Consolas, monospace; margin: 6px 0; }
  .meter { height: 10px; border: 1px solid var(--ink); border-radius: 5px; overflow: hidden; }
  .meter div { height: 100%; background: var(--ink); width: 0; transition: width .5s; }
  .muted { color: var(--dim); font-size: .92rem; margin-top: 6px; }
  form { display: grid; grid-template-columns: repeat(auto-fit, minmax(130px, 1fr)); gap: 10px; align-items: end; }
  label { display: block; font-size: .85rem; color: var(--dim); margin-bottom: 4px; }
  select, input, button { width: 100%; font: inherit; padding: 10px; border-radius: 8px; border: 1px solid var(--line); background: #10181f; color: var(--ink); }
  button { cursor: pointer; background: var(--ink); color: var(--bg); border: 0; font-weight: bold; }
  button.small { width: auto; padding: 6px 12px; background: none; color: var(--ink); border: 1px solid var(--line); font-weight: normal; }
  button:disabled { opacity: .5; }
  .list { display: grid; gap: 12px; }
  .list h3 { margin: 0 0 8px; font-size: 1rem; }
  .row { display: flex; justify-content: space-between; align-items: center; gap: 10px; padding: 8px 0; border-top: 1px solid var(--line); }
  .row:first-of-type { border-top: 0; }
  .row b { font-family: "DejaVu Sans Mono", Menlo, Consolas, monospace; }
  #msg { min-height: 1.4em; margin-top: 10px; }
  #msg.bad, #fwmsg.bad { color: var(--bad); }
  #fwmsg { min-height: 1.4em; margin-top: 10px; }
  .fwhead { display: flex; justify-content: space-between; align-items: center; gap: 10px; }
  .tag { font-size: .8rem; color: var(--dim); border: 1px solid var(--line); border-radius: 6px; padding: 1px 6px; margin-left: 6px; }
  .notes { color: var(--dim); font-size: .92rem; }
</style>
</head>
<body>
<main>
  <header><h1>Garduino</h1><span id="clock"></span></header>

  <div class="plants" id="plants"></div>

  <h2>Add a watering cycle</h2>
  <form id="add" class="card">
    <div><label for="plant">Plant</label><select id="plant"></select></div>
    <div><label for="day">Day</label><select id="day"></select></div>
    <div><label for="time">Time</label><input id="time" type="time" value="08:00" required></div>
    <div><label for="amount">Amount (mL)</label><input id="amount" type="number" min="1" max="2000" value="50" required></div>
    <div><button type="submit">Add</button></div>
  </form>
  <div id="msg"></div>

  <h2>Schedule</h2>
  <div class="list" id="list"></div>

  <h2>Firmware</h2>
  <div class="card">
    <div class="fwhead"><span>Running <b id="fwnow"></b></span>
      <button class="small" id="fwcheck">Check for updates</button></div>
    <div id="fwlist"></div>
  </div>
  <div id="fwmsg"></div>
</main>

<script>
const DAYS = ["Monday", "Tuesday", "Wednesday", "Thursday", "Friday", "Saturday", "Sunday"];
const $ = id => document.getElementById(id);
const pad = n => String(n).padStart(2, "0");
const when = c => `${DAYS[c.day].slice(0, 3)} ${c.hour}:${pad(c.minute)}`;
let state = null;

DAYS.forEach((d, i) => $("day").add(new Option(d, i)));

function say(text, bad) {
  $("msg").textContent = text;
  $("msg").className = bad ? "bad" : "";
}

function render() {
  $("clock").textContent = state.time || "Clock not set yet";

  // Plant cards
  $("plants").innerHTML = "";
  state.plants.forEach(p => {
    const card = document.createElement("div");
    card.className = "card plant";
    const m = p.moisture == null ? 0 : Math.max(0, Math.min(100, Math.round(p.moisture)));
    card.innerHTML = `<div class="name"></div><div class="state"></div>
      <div class="meter"><div style="width:${m}%"></div></div>
      <div class="muted"></div>`;
    card.querySelector(".name").textContent = p.name;
    card.querySelector(".state").textContent = p.state;
    card.querySelector(".muted").textContent =
      `Moisture ${m}% · Next: ${p.next ? `${when(p.next)}, ${p.next.amount} mL` : "none"}`;
    $("plants").append(card);
  });

  // Plant choices in the form (keep the current choice)
  const chosen = $("plant").value;
  $("plant").innerHTML = "";
  state.plants.forEach((p, i) => $("plant").add(new Option(p.name, i + 1)));
  if (chosen) $("plant").value = chosen;

  // Schedule, one block per plant
  $("list").innerHTML = "";
  state.plants.forEach((p, i) => {
    const block = document.createElement("div");
    block.className = "card";
    const h = document.createElement("h3");
    h.textContent = p.name;
    block.append(h);
    const mine = state.cycles.filter(c => c.plant === i + 1);
    if (!mine.length) {
      const none = document.createElement("div");
      none.className = "muted";
      none.textContent = "No cycles scheduled.";
      block.append(none);
    }
    mine.forEach(c => {
      const row = document.createElement("div");
      row.className = "row";
      row.innerHTML = `<span><b>${when(c)}</b> · ${c.amount} mL</span>`;
      const btn = document.createElement("button");
      btn.className = "small";
      btn.textContent = "Remove";
      btn.onclick = () => {
        if (confirm(`Remove ${when(c)} (${c.amount} mL) for ${p.name}?`)) send("/api/cycles/remove", c);
      };
      row.append(btn);
      block.append(row);
    });
    $("list").append(block);
  });
}

async function load() {
  try {
    const r = await fetch("/api/status", { cache: "no-store" });
    state = await r.json();
    render();
    followInstall();
  } catch (e) {
    if (!installing) say("Can't reach the Garduino. Is it powered and on Wi-Fi?", true);
  }
}

async function send(url, cycle) {
  const buttons = document.querySelectorAll("button");
  buttons.forEach(b => b.disabled = true);
  try {
    const r = await fetch(url, { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(cycle) });
    const reply = await r.json();
    if (!r.ok) throw new Error(reply.error || "Something went wrong");
    state = reply;
    render();
    say(url.endsWith("add") ? `Added ${when(cycle)}, ${cycle.amount} mL.` : "Removed.");
  } catch (e) {
    say(e.message === "Failed to fetch" ? "Can't reach the Garduino." : e.message, true);
  } finally {
    buttons.forEach(b => b.disabled = false);
  }
}

$("add").onsubmit = e => {
  e.preventDefault();
  const [hour, minute] = $("time").value.split(":").map(Number);
  send("/api/cycles/add", {
    plant: Number($("plant").value), day: Number($("day").value),
    hour, minute, amount: Number($("amount").value),
  });
};

// ----- Firmware: every version published to the Pi -----
let installing = null;   // { version, since } while an install is under way

function fwsay(text, bad) {
  $("fwmsg").textContent = text;
  $("fwmsg").className = bad ? "bad" : "";
}

function cmpVersion(a, b) {
  const x = a.split(".").map(Number), y = b.split(".").map(Number);
  for (let i = 0; i < 3; i++) if ((x[i] || 0) !== (y[i] || 0)) return (x[i] || 0) - (y[i] || 0);
  return 0;
}

async function checkFirmware() {
  $("fwcheck").disabled = true;
  fwsay("Asking the Pi...");
  try {
    const r = await fetch("/api/firmware", { cache: "no-store" });
    const reply = await r.json();
    if (!r.ok) throw new Error(reply.error || "Something went wrong");
    showVersions(reply);
  } catch (e) {
    fwsay(e.message === "Failed to fetch" ? "Can't reach the Garduino." : e.message, true);
  } finally {
    $("fwcheck").disabled = false;
  }
}

function showVersions(reply) {
  const list = $("fwlist");
  list.innerHTML = "";
  const newest = reply.versions[0];
  fwsay(!newest ? "The Pi has no versions yet. Publish one from PlatformIO." :
        cmpVersion(newest.version, reply.current) > 0 ? `v${newest.version} is available.` :
        "This is the newest version.");
  reply.versions.forEach(v => {
    const row = document.createElement("div");
    row.className = "row";
    const info = document.createElement("span");
    const name = document.createElement("b");
    name.textContent = "v" + v.version;
    info.append(name);
    const age = cmpVersion(v.version, reply.current);
    const tag = document.createElement("span");
    tag.className = "tag";
    tag.textContent = age === 0 ? "running" : age > 0 ? "newer" : "older";
    info.append(tag);
    const notes = document.createElement("div");
    notes.className = "notes";
    notes.textContent = [v.published, v.notes].filter(Boolean).join(" · ");
    info.append(notes);
    row.append(info);
    if (age !== 0) {
      const btn = document.createElement("button");
      btn.className = "small";
      btn.textContent = age > 0 ? "Install" : "Go back";
      btn.onclick = () => install(v.version, age < 0);
      row.append(btn);
    }
    list.append(row);
  });
}

async function install(version, older) {
  const what = older ? `Go back to the older v${version}?` : `Install v${version}?`;
  if (!confirm(`${what} The Garduino restarts, which takes about a minute. Watering isn't affected.`)) return;
  document.querySelectorAll("#fwlist button, #fwcheck").forEach(b => b.disabled = true);
  try {
    const r = await fetch("/api/firmware/install", { method: "POST", headers: { "Content-Type": "application/json" },
                                                     body: JSON.stringify({ version }) });
    const reply = await r.json();
    if (!r.ok) throw new Error(reply.error || "Something went wrong");
    installing = { version, since: Date.now() };
    // Watch closely while it installs and restarts
    const watch = setInterval(() => installing ? load() : clearInterval(watch), 3000);
    $("fwlist").innerHTML = "";
    fwsay(`Installing v${version}. Don't unplug the Garduino; this page will update when it's back.`);
  } catch (e) {
    fwsay(e.message === "Failed to fetch" ? "Can't reach the Garduino." : e.message, true);
    document.querySelectorAll("#fwlist button, #fwcheck").forEach(b => b.disabled = false);
  }
}

// Called with every status: notices when an install has finished or failed
function followInstall() {
  $("fwnow").textContent = "v" + state.firmware;
  if (!installing) return;
  if (state.firmware === installing.version) {
    fwsay(`Now running v${installing.version}.`);
    installing = null;
    $("fwcheck").disabled = false;
  } else if (state.update_error) {
    fwsay(state.update_error, true);
    installing = null;
    $("fwcheck").disabled = false;
  } else if (Date.now() - installing.since > 180000) {
    fwsay("The install is taking longer than expected. Check the Garduino's screen.", true);
    installing = null;
    $("fwcheck").disabled = false;
  }
}

$("fwcheck").onclick = checkFirmware;

load();
setInterval(() => load(), 15000);
</script>
</body>
</html>
)rawliteral";
