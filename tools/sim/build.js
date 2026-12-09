#!/usr/bin/env node
/*
 * SapphireLib simulator: build.js
 *
 * Bundles the simulator and the path planner each into one self-contained
 * HTML file, for handing to a teammate as a single attachment or opening on a
 * laptop without the repo:
 *
 *   node tools/sim/build.js         → tools/sim/dist/sapphire-sim.html and sapphire-paths.html
 *   node tools/sim/build.js out/    → out/sapphire-sim.html and out/sapphire-paths.html
 *
 * It inlines css/sim.css and every script a page loads, in the same order,
 * including the analyzer's scripts the pages share, and nothing else changes:
 * each file behaves exactly like its page. No dependencies. dist/ is ignored
 * by git; index.html and planner.html stay the source.
 *
 * Team 96671H: Hitmen
 */
'use strict';

const fs = require('fs');
const path = require('path');

const root = __dirname;
const outDir = process.argv[2] ? path.resolve(process.argv[2]) : path.join(root, 'dist');
const PAGES = [['index.html', 'sapphire-sim.html'], ['planner.html', 'sapphire-paths.html']];

// A literal "</script" or "</style" inside inlined code would end the element
// early; "<\/" means the same thing to JavaScript and CSS never contains it.
const inlineSafe = (text, tag) => text.replace(new RegExp(`</${tag}`, 'gi'), `<\\/${tag}`);

for (const [page, name] of PAGES) {
  let html = fs.readFileSync(path.join(root, page), 'utf8');
  let inlined = 0;

  html = html.replace(/<link rel="stylesheet" href="(css\/[^"]+)">/g, (_, href) => {
    inlined++;
    const css = fs.readFileSync(path.join(root, href), 'utf8');
    return `<style>\n${inlineSafe(css, 'style')}</style>`;
  });
  html = html.replace(/<script src="((?:\.\.\/analyzer\/)?js\/[^"]+)"><\/script>/g, (_, src) => {
    inlined++;
    const js = fs.readFileSync(path.join(root, src), 'utf8');
    return `<script>\n${inlineSafe(js, 'script')}</script>`;
  });
  // the pages link to each other: in the bundle, to each other's bundle
  for (const [other, otherName] of PAGES) html = html.split(`href="${other}"`).join(`href="${otherName}"`);

  // Anything still pointing into the repo would break once the file moves.
  const leftover = html.match(/(?:src|href)="(?:\.\.\/|css\/|js\/)[^"]+"/g);
  if (leftover) {
    console.error(`build.js: ${page}: not inlined: ${leftover.join(', ')}`);
    process.exit(1);
  }

  const out = path.join(outDir, name);
  fs.mkdirSync(outDir, { recursive: true });
  fs.writeFileSync(out, html);
  console.log(`${path.relative(process.cwd(), out)}: ${inlined} files inlined, ${(html.length / 1024).toFixed(0)} KB`);
}
