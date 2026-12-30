# Course website

Public, student-facing site, deployed to GitHub Pages by `.github/workflows/pages.yml` on every push to `main` that touches `site/` or `tools/`.

Plain HTML and one stylesheet (`assets/style.css`); no generator to install.

```
index.html            Home
meetings/index.html   Meetings by module (tiles)
tools/index.html      Tool cards
assets/               style.css, favicon.svg
build.sh              Assembles _site/ = these pages + the browser tools
```

## Preview locally

```
bash site/build.sh
python3 -m http.server 8000 --directory _site
```

then open http://localhost:8000/.

## What gets published

Only what `build.sh` copies: the files in this folder and `tools/cascade-pid-bench/` and `tools/hover-endurance-calculator/`. The build refuses Office files and anything named like an answer key or solution. Never add answer keys here. Slides need Jiarong's approval and an image-rights check before they are added.

## Adding a meeting

Copy an `<article class="tile">` block in `meetings/index.html` and change the number, title, description and links.

## Light / dark mode

Every page (the three site pages and both tools) has a sun/moon button in its header. The same small inline `<script>` at the top of each page's `<head>` sets `data-theme="light|dark"` on `<html>` before the page draws: the saved choice (`localStorage` key `me4080-theme`, shared by all pages) or else the computer's setting. Colours come from CSS variables with a `:root[data-theme="dark"]` block in `assets/style.css` and in each tool. If you change the script, change it in all five files.
