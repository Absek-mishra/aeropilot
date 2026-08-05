(() => {
  // Static example grid straight from the documentation, purely illustrative.
  const exampleGrid = [
    [0, 0, 0, 0, 0],
    [0, 1, 1, 0, 0],
    [0, 0, 0, 0, 0],
    [0, 0, 2, 0, 0],
  ];

  function renderExampleGrid() {
    const wrap = document.getElementById("gridDemo");
    exampleGrid.forEach(row => {
      const rowEl = document.createElement("div");
      rowEl.className = "grow";
      row.forEach(val => {
        const cellEl = document.createElement("div");
        cellEl.className = "gcell" + (val === 1 ? " blocked" : val === 2 ? " restricted" : "");
        cellEl.textContent = val;
        rowEl.appendChild(cellEl);
      });
      wrap.appendChild(rowEl);
    });
  }

  async function runComparison() {
    const btn = document.getElementById("btnCompare");
    btn.disabled = true;
    btn.textContent = "Running...";

    const res = await fetch("/api/pathfind", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ algorithm: "compare" }),
    });
    const data = await res.json();

    document.getElementById("aStarNodes").textContent = data.astar.nodes_explored;
    document.getElementById("aStarTime").textContent = data.astar.time_ms;
    document.getElementById("aStarLen").textContent = data.astar.path_length;

    document.getElementById("dijkstraNodes").textContent = data.dijkstra.nodes_explored;
    document.getElementById("dijkstraTime").textContent = data.dijkstra.time_ms;
    document.getElementById("dijkstraLen").textContent = data.dijkstra.path_length;

    const eff = data.path_efficiency;
    document.getElementById("efficiencyVal").textContent = eff ? eff.toFixed(3) : "n/a";
    document.getElementById("efficiencyFill").style.width = eff ? `${Math.min(eff * 100, 100)}%` : "0%";

    btn.disabled = false;
    btn.textContent = "Run Comparison";
  }

  document.getElementById("btnCompare").addEventListener("click", runComparison);
  renderExampleGrid();
  runComparison();
})();
