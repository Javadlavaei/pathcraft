import { useEffect, useRef, useState, type PointerEvent } from "react";
import {
  ALGO_COLORS,
  type BrushTool,
  type Coord,
  type SolveResult,
} from "../types/pathcraft";

interface GridCanvasProps {
  grid: number[];
  width: number;
  height: number;
  start: Coord;
  goal: Coord;
  results: SolveResult[];
  activeAlgo: string | null;
  stepLimit: number;
  brush: BrushTool;
  onCellEdit: (x: number, y: number) => void;
}

function cellColor(val: number): string {
  if (val === 0) return "#1e293b";
  if (val === 1) return "#0b1120";
  if (val === 2) return "#12241c";
  if (val <= 4) return "#1c3322";
  if (val <= 7) return "#2f2419";
  return "#3b2323";
}

export function GridCanvas({
  grid,
  width,
  height,
  start,
  goal,
  results,
  activeAlgo,
  stepLimit,
  brush,
  onCellEdit,
}: GridCanvasProps) {
  const canvasRef = useRef<HTMLCanvasElement | null>(null);
  const [drawing, setDrawing] = useState(false);

  const cellPx = Math.max(6, Math.floor(624 / Math.max(width, height)));
  const pxW = width * cellPx;
  const pxH = height * cellPx;

  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas) return;
    const ctx = canvas.getContext("2d");
    if (!ctx) return;

    const dpr = window.devicePixelRatio || 1;
    canvas.width = pxW * dpr;
    canvas.height = pxH * dpr;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

    for (let y = 0; y < height; y++) {
      for (let x = 0; x < width; x++) {
        ctx.fillStyle = cellColor(grid[y * width + x]);
        ctx.fillRect(x * cellPx, y * cellPx, cellPx, cellPx);
      }
    }

    if (cellPx >= 10) {
      ctx.strokeStyle = "rgba(148, 163, 184, 0.08)";
      ctx.lineWidth = 1;
      ctx.beginPath();
      for (let x = 0; x <= width; x++) {
        ctx.moveTo(x * cellPx + 0.5, 0);
        ctx.lineTo(x * cellPx + 0.5, pxH);
      }
      for (let y = 0; y <= height; y++) {
        ctx.moveTo(0, y * cellPx + 0.5);
        ctx.lineTo(pxW, y * cellPx + 0.5);
      }
      ctx.stroke();
    }

    const activeRes = results.find((r) => r.algorithm === activeAlgo) ?? results[0];
    if (activeRes && activeRes.visited.length > 0) {
      const cap = Math.min(stepLimit, activeRes.visited.length);
      for (let i = 0; i < cap; i++) {
        const [vx, vy] = activeRes.visited[i];
        const ratio = i / Math.max(1, activeRes.visited.length);
        const hue = 205 - ratio * 55;
        ctx.fillStyle = `hsla(${hue}, 82%, 56%, 0.34)`;
        ctx.fillRect(vx * cellPx + 1, vy * cellPx + 1, Math.max(1, cellPx - 2), Math.max(1, cellPx - 2));
      }
    }

    for (const r of results) {
      if (!r.found || r.path.length < 2) continue;
      const isFocused = activeRes ? r.algorithm === activeRes.algorithm : false;
      ctx.strokeStyle = ALGO_COLORS[r.algorithm] ?? "#38bdf8";
      ctx.lineWidth = isFocused ? Math.max(2.5, cellPx * 0.32) : Math.max(1.5, cellPx * 0.16);
      ctx.globalAlpha = isFocused ? 0.98 : 0.62;
      ctx.lineJoin = "round";
      ctx.lineCap = "round";
      ctx.beginPath();
      const [sx, sy] = r.path[0];
      ctx.moveTo((sx + 0.5) * cellPx, (sy + 0.5) * cellPx);
      for (let i = 1; i < r.path.length; i++) {
        const [px, py] = r.path[i];
        ctx.lineTo((px + 0.5) * cellPx, (py + 0.5) * cellPx);
      }
      ctx.stroke();
    }
    ctx.globalAlpha = 1;

    ctx.fillStyle = "#22c55e";
    ctx.beginPath();
    ctx.arc((start[0] + 0.5) * cellPx, (start[1] + 0.5) * cellPx, cellPx * 0.42, 0, Math.PI * 2);
    ctx.fill();

    ctx.fillStyle = "#ef4444";
    ctx.beginPath();
    ctx.arc((goal[0] + 0.5) * cellPx, (goal[1] + 0.5) * cellPx, cellPx * 0.42, 0, Math.PI * 2);
    ctx.fill();
  }, [grid, width, height, start, goal, results, activeAlgo, stepLimit, cellPx, pxW, pxH]);

  function locateCell(e: PointerEvent<HTMLCanvasElement>): [number, number] | null {
    const rect = e.currentTarget.getBoundingClientRect();
    const x = Math.floor(((e.clientX - rect.left) / rect.width) * width);
    const y = Math.floor(((e.clientY - rect.top) / rect.height) * height);
    if (x < 0 || y < 0 || x >= width || y >= height) return null;
    return [x, y];
  }

  return (
    <canvas
      ref={canvasRef}
      style={{ width: `${pxW}px`, maxWidth: "100%", height: "auto" }}
      className={`grid-canvas brush-${brush}`}
      onPointerDown={(e) => {
        setDrawing(true);
        const pt = locateCell(e);
        if (pt) onCellEdit(pt[0], pt[1]);
      }}
      onPointerMove={(e) => {
        if (!drawing || brush === "start" || brush === "goal") return;
        const pt = locateCell(e);
        if (pt) onCellEdit(pt[0], pt[1]);
      }}
      onPointerUp={() => setDrawing(false)}
      onPointerLeave={() => setDrawing(false)}
    />
  );
}
