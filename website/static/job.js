"use strict";

// Job status page: poll the status every 3 s until the job is finished, show
// the timeline, and offer Cancel while the job can still be cancelled.

(function () {
  const root = document.getElementById("job-status");
  const key = new URLSearchParams(window.location.search).get("key") || "";
  const apiUrl = root.dataset.api;
  const cancelUrl = root.dataset.cancel;
  const stateLabel = document.getElementById("state-label");
  const stateExtra = document.getElementById("state-extra");
  const progress = document.getElementById("progress");
  const cancelButton = document.getElementById("cancel");
  const timeline = document.getElementById("timeline");
  const message = document.getElementById("message");
  const POLL_MS = 3000;
  let timer = null;

  function showMessage(text, isError) {
    message.textContent = text || "";
    message.classList.toggle("error", Boolean(isError));
  }

  function localTime(iso) {
    const date = new Date(iso);
    return Number.isNaN(date.getTime()) ? iso : date.toLocaleTimeString();
  }

  function render(status) {
    stateLabel.textContent = status.label;
    const extra = [];
    if (status.queue_position) {
      extra.push(`Position in the queue: ${status.queue_position}.`);
    }
    if (status.parts) {
      extra.push(`Part ${status.part || 1} of ${status.parts}.`);
    }
    stateExtra.textContent = extra.join(" ");
    if (status.progress === null || status.progress === undefined) {
      progress.hidden = true;
    } else {
      progress.hidden = false;
      progress.value = status.progress;
    }
    cancelButton.hidden = !status.cancellable;

    timeline.textContent = "";
    for (const event of status.events) {
      const item = document.createElement("li");
      const time = document.createElement("time");
      time.dateTime = event.at;
      time.textContent = localTime(event.at);
      const text = document.createElement("span");
      text.textContent = event.label + (event.parts ? ` (part ${event.part || 1} of ${event.parts})` : "");
      if (event.detail) {
        const detail = document.createElement("span");
        detail.className = "detail";
        detail.textContent = event.detail;
        text.appendChild(detail);
      }
      item.append(time, text);
      timeline.appendChild(item);
    }
    root.dataset.terminal = status.terminal ? "true" : "false";
  }

  async function poll() {
    try {
      const response = await fetch(apiUrl, { headers: { "X-Job-Key": key }, cache: "no-store" });
      if (response.ok) {
        const status = await response.json();
        render(status);
        if (status.terminal) {
          return;
        }
      } else if (response.status === 403 || response.status === 404) {
        showMessage("This link isn't valid any more.", true);
        return;
      }
    } catch (error) {
      // Network blip: try again on the next tick.
    }
    timer = window.setTimeout(poll, POLL_MS);
  }

  async function cancel() {
    if (!window.confirm("Cancel this drawing? This can't be undone.")) {
      return;
    }
    cancelButton.disabled = true;
    try {
      const response = await fetch(cancelUrl, {
        method: "POST",
        headers: { "Content-Type": "application/json", "X-Job-Key": key },
        body: JSON.stringify({ key })
      });
      const data = await response.json().catch(() => ({}));
      if (response.ok) {
        render(data);
        showMessage("Cancelled.");
        window.clearTimeout(timer);
      } else {
        showMessage(data.message || `Couldn't cancel (HTTP ${response.status}).`, true);
      }
    } catch (error) {
      showMessage("Couldn't reach the server. Try again.", true);
    }
    cancelButton.disabled = false;
  }

  cancelButton.addEventListener("click", cancel);
  // Show local times right away, then keep polling until the job is finished.
  for (const time of timeline.querySelectorAll("time")) {
    time.textContent = localTime(time.dateTime);
  }
  if (root.dataset.terminal !== "true") {
    timer = window.setTimeout(poll, POLL_MS);
  }
})();
