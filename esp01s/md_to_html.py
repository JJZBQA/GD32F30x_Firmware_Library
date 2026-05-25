"""
ESP8266 AT Commands Reference - Markdown to HTML Converter
Converts the markdown reference doc into an HTML page with copy buttons on command blocks.
"""

import re

MD_FILE = r"D:\Desktop\GD32f303\GD32F30x_Firmware_Library_V3.0.3\esp01s\ESP8266_AT_Commands_Reference.md"
HTML_FILE = r"D:\Desktop\GD32f303\GD32F30x_Firmware_Library_V3.0.3\esp01s\ESP8266_AT_Commands_Reference.html"

HTML_TEMPLATE = r'''<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>ESP8266 AT 命令完整参考手册</title>
<style>
  *, *::before, *::after { box-sizing: border-box; margin: 0; padding: 0; }
  body {
    font-family: -apple-system, "Microsoft YaHei", "PingFang SC", sans-serif;
    background: #f5f5f5; color: #1a1a2e; line-height: 1.7;
    padding: 20px;
  }
  .container { max-width: 960px; margin: 0 auto; }

  /* Header */
  .header {
    background: linear-gradient(135deg, #0f0c29, #302b63);
    color: #fff; padding: 40px 30px; border-radius: 12px; margin-bottom: 24px;
  }
  .header h1 { font-size: 26px; margin-bottom: 8px; }
  .header p { opacity: 0.8; font-size: 14px; }

  /* TOC */
  .toc {
    background: #fff; border-radius: 10px; padding: 24px 28px; margin-bottom: 24px;
    box-shadow: 0 2px 8px rgba(0,0,0,0.06);
  }
  .toc h2 { font-size: 18px; margin-bottom: 12px; color: #302b63; }
  .toc a {
    display: block; padding: 4px 0; color: #4066b3; text-decoration: none;
    font-size: 14px; transition: color 0.2s;
  }
  .toc a:hover { color: #1a1a2e; }
  .toc .l2 { padding-left: 20px; font-size: 13px; }

  /* Cards */
  .section-title {
    font-size: 22px; margin: 32px 0 16px; padding-bottom: 8px;
    border-bottom: 3px solid #302b63; color: #302b63;
  }
  .card {
    background: #fff; border-radius: 10px; margin-bottom: 16px;
    box-shadow: 0 2px 8px rgba(0,0,0,0.06); overflow: hidden;
  }
  .card-header {
    padding: 14px 20px; cursor: pointer; user-select: none;
    display: flex; justify-content: space-between; align-items: center;
    transition: background 0.2s;
  }
  .card-header:hover { background: #f8f8ff; }
  .card-header h3 { font-size: 15px; color: #1a1a2e; flex: 1; }
  .card-header .toggle { font-size: 12px; color: #999; transition: transform 0.2s; }
  .card-header .toggle.open { transform: rotate(180deg); }
  .card-body { padding: 0 20px 16px; }

  /* Description */
  .desc { font-size: 14px; color: #555; margin-bottom: 12px; }

  /* Code block */
  .code-wrap { position: relative; margin-bottom: 10px; }
  .code-wrap:last-child { margin-bottom: 0; }
  .code-label {
    font-size: 11px; font-weight: 600; color: #888; margin-bottom: 4px;
    text-transform: uppercase; letter-spacing: 0.5px;
  }
  .code-block {
    background: #1e1e2e; color: #cdd6f4; border-radius: 8px; padding: 14px 16px;
    font-family: "Cascadia Code", "Fira Code", "Consolas", monospace;
    font-size: 13px; line-height: 1.6; overflow-x: auto; white-space: pre-wrap;
    word-break: break-all; position: relative;
  }
  .copy-btn {
    position: absolute; top: 8px; right: 8px;
    background: rgba(255,255,255,0.1); border: 1px solid rgba(255,255,255,0.2);
    color: #cdd6f4; border-radius: 6px; padding: 4px 10px; cursor: pointer;
    font-size: 11px; transition: all 0.2s; opacity: 0; font-family: inherit;
  }
  .code-wrap:hover .copy-btn { opacity: 1; }
  .copy-btn:hover { background: rgba(255,255,255,0.2); }
  .copy-btn.copied { background: #2d9f4e; border-color: #2d9f4e; }

  /* Tables */
  table {
    width: 100%; border-collapse: collapse; margin: 10px 0; font-size: 13px;
  }
  th, td { border: 1px solid #e0e0e0; padding: 8px 12px; text-align: left; }
  th { background: #f0f0ff; font-weight: 600; }

  /* Expand all button */
  .toolbar { display: flex; gap: 10px; margin-bottom: 16px; flex-wrap: wrap; }
  .toolbar button {
    background: #fff; border: 1px solid #ddd; border-radius: 8px;
    padding: 8px 16px; cursor: pointer; font-size: 13px; transition: all 0.2s;
    font-family: inherit;
  }
  .toolbar button:hover { background: #f0f0ff; border-color: #302b63; }

  /* Search */
  .search-box {
    width: 100%; padding: 10px 16px; border: 2px solid #e0e0e0;
    border-radius: 8px; font-size: 14px; margin-bottom: 16px;
    outline: none; transition: border-color 0.2s; font-family: inherit;
  }
  .search-box:focus { border-color: #302b63; }
  .search-highlight { background: #fff3a8; }

  /* Responsive */
  @media (max-width: 640px) {
    body { padding: 12px; }
    .header { padding: 24px 16px; }
    .header h1 { font-size: 20px; }
    .card-body { padding: 0 14px 12px; }
  }

  /* Scrollbar */
  .code-block::-webkit-scrollbar { height: 4px; }
  .code-block::-webkit-scrollbar-track { background: transparent; }
  .code-block::-webkit-scrollbar-thumb { background: #555; border-radius: 2px; }

  /* Note / warning */
  .note {
    background: #fff8e1; border-left: 4px solid #f9a825; padding: 10px 14px;
    border-radius: 4px; margin: 10px 0; font-size: 13px; color: #5d4037;
  }

  /* Print */
  @media print {
    .copy-btn, .toolbar, .search-box, .toc { display: none; }
    .card { break-inside: avoid; box-shadow: none; border: 1px solid #ddd; }
    .card-body { display: block !important; }
    .header { background: #302b63 !important; -webkit-print-color-adjust: exact; }
  }
</style>
</head>
<body>
<div class="container">

<div class="header">
  <h1>ESP8266 AT 命令完整参考手册</h1>
  <p>适用于 ESP-01S 模组 &nbsp;|&nbsp; 基于 ESP-AT 官方文档 &nbsp;|&nbsp; 点击命令框右上角 <b>📋</b> 一键复制</p>
</div>

<input type="text" class="search-box" id="search" placeholder="🔍 搜索命令 (如 AT+CIPSTART, MQTT, SSID...)">

<div class="toolbar">
  <button onclick="expandAll(true)">展开全部</button>
  <button onclick="expandAll(false)">折叠全部</button>
</div>

<div id="content">{CONTENT}</div>

</div>

<script>
// Copy function
function copyText(btn, text) {
  navigator.clipboard.writeText(text).then(() => {
    btn.textContent = '✓ 已复制';
    btn.classList.add('copied');
    setTimeout(() => {
      btn.textContent = '📋 复制';
      btn.classList.remove('copied');
    }, 1500);
  }).catch(() => {
    // Fallback
    const ta = document.createElement('textarea');
    ta.value = text; ta.style.position = 'fixed'; ta.style.opacity = '0';
    document.body.appendChild(ta); ta.select();
    document.execCommand('copy'); document.body.removeChild(ta);
    btn.textContent = '✓ 已复制';
    btn.classList.add('copied');
    setTimeout(() => { btn.textContent = '📋 复制'; btn.classList.remove('copied'); }, 1500);
  });
}

// Toggle cards
function toggleCard(header) {
  const body = header.nextElementSibling;
  const arrow = header.querySelector('.toggle');
  if (body.style.display === 'none') {
    body.style.display = 'block'; arrow.classList.add('open');
  } else {
    body.style.display = 'none'; arrow.classList.remove('open');
  }
}

function expandAll(open) {
  document.querySelectorAll('.card-body').forEach(el => { el.style.display = open ? 'block' : 'none'; });
  document.querySelectorAll('.toggle').forEach(el => {
    el.classList.toggle('open', open);
  });
}

// Search
let searchTimeout;
document.getElementById('search').addEventListener('input', function() {
  clearTimeout(searchTimeout);
  searchTimeout = setTimeout(() => {
    const q = this.value.trim().toLowerCase();
    // Clear highlights
    document.querySelectorAll('.search-highlight').forEach(el => {
      const p = el.parentNode; p.replaceChild(document.createTextNode(el.textContent), el);
      p.normalize();
    });
    document.querySelectorAll('.card').forEach(c => { c.style.display = ''; });
    if (!q) return;
    document.querySelectorAll('.card').forEach(c => {
      const text = c.textContent.toLowerCase();
      c.style.display = text.includes(q) ? '' : 'none';
    });
  }, 200);
});

// Open first card by default
document.addEventListener('DOMContentLoaded', () => {
  const first = document.querySelector('.card-body');
  if (first) first.style.display = 'block';
});
</script>
</body>
</html>'''
TEMPLATE = HTML_TEMPLATE

def md_to_html(md_text):
    """Convert markdown content to HTML with copy buttons on code blocks."""
    lines = md_text.split('\n')
    html_parts = []
    in_code = False
    code_content = []
    code_start_idx = None

    # Section tracking for TOC generation
    sections = []

    i = 0
    while i < len(lines):
        line = lines[i]

        # Code block
        if line.startswith('```'):
            if not in_code:
                in_code = True
                code_content = ['']
                code_start_idx = i
                # Check for a label before the code block
                label = ''
                if i > 0:
                    prev = lines[i-1].strip()
                    if prev.startswith('**') and prev.endswith('**'):
                        label = prev.strip('*').strip(':').strip()
                html_parts.append(f'<div class="code-wrap">'
                    f'<div class="code-label">{label}</div>'
                    f'<div class="code-block" id="cb-{hash(str(i))}">')
            else:
                in_code = False
                code_text = '\n'.join(code_content[1:]) if len(code_content) > 1 else ''
                # Close the code block div
                escaped = code_text.replace('`', '\\`').replace('${', '\\${')
                html_parts.append(f'<button class="copy-btn" onclick="copyText(this,`{escaped}`)">📋 复制</button>')
                html_parts.append('</div></div>')
                code_content = []
            i += 1
            continue

        if in_code:
            code_content.append(line)
            # Escape HTML
            escaped = line.replace('&', '&amp;').replace('<', '&lt;').replace('>', '&gt;')
            html_parts.append(escaped + '\n')
            i += 1
            continue

        # Headers
        if line.startswith('### '):
            title = line[4:].strip()
            html_parts.append(f'</div></div>\n') if i > 0 else None
            html_parts.append(f'<div class="card">'
                f'<div class="card-header" onclick="toggleCard(this)">'
                f'<h3>{title}</h3><span class="toggle">▼</span></div>'
                f'<div class="card-body" style="display:none">')
            i += 1
            continue

        if line.startswith('## '):
            title = line[3:].strip()
            # Close previous section card if open
            html_parts.append(f'</div></div>\n') if i > 0 else None
            html_parts.append(f'<h2 class="section-title" id="{title}">{title}</h2>')
            i += 1
            continue

        # Paragraphs with formatting
        if line.startswith('**说明**'):
            content = line.replace('**说明**:', '').strip()
            html_parts.append(f'<div class="desc">📌 {content}</div>')
            i += 1
            continue

        if line.startswith('**注意**'):
            content = line.replace('**注意**:', '').strip()
            html_parts.append(f'<div class="note">⚠️ <strong>注意:</strong> {content}</div>')
            i += 1
            continue

        # Tables
        if line.startswith('|') and i+2 < len(lines) and lines[i+1].startswith('|---'):
            rows = []
            while i < len(lines) and lines[i].startswith('|'):
                if not lines[i].startswith('|---'):
                    cells = [c.strip() for c in lines[i].split('|')[1:-1]]
                    rows.append(cells)
                i += 1
            if rows:
                html_parts.append('<table><thead><tr>')
                for h in rows[0]:
                    html_parts.append(f'<th>{h}</th>')
                html_parts.append('</tr></thead><tbody>')
                for row in rows[1:]:
                    html_parts.append('<tr>')
                    for c in row:
                        html_parts.append(f'<td>{c}</td>')
                    html_parts.append('</tr>')
                html_parts.append('</tbody></table>')
            continue

        # Regular text
        stripped = line.strip()
        if stripped == '---':
            html_parts.append('<hr style="margin:16px 0;border:none;border-top:1px solid #e0e0e0">')
        elif stripped == '':
            pass
        elif stripped.startswith('* '):
            html_parts.append(f'<li style="margin-left:16px;font-size:14px;color:#555">{stripped[2:]}</li>')
        elif stripped.startswith('1. ') or stripped.startswith('2. ') or stripped.startswith('3. ') or stripped.startswith('4. '):
            html_parts.append(f'<li style="margin-left:16px;font-size:14px">{stripped[3:]}</li>')
        elif stripped.startswith('**参数**'):
            pass  # Skip parameter headers (tables cover this)
        elif stripped.startswith('**响应**'):
            pass  # Skip response headers (code blocks cover this)
        elif stripped.startswith('**命令**'):
            pass
        elif stripped.startswith('**查询命令**') or stripped.startswith('**执行命令**') or stripped.startswith('**设置命令**'):
            pass
        elif stripped.startswith('**'):
            html_parts.append(f'<p style="font-size:14px;color:#555;margin:6px 0">{stripped}</p>')
        else:
            # Bold text in line
            text = stripped.replace('**', '<strong>', 1).replace('**', '</strong>', 1) if stripped.count('**') >= 2 else stripped
            if text:
                html_parts.append(f'<p style="font-size:14px;color:#555;margin:6px 0">{text}</p>')

        i += 1

    # Close last open divs
    html_parts.append('</div></div>')

    return ''.join(html_parts)

# Read markdown
with open(MD_FILE, 'r', encoding='utf-8') as f:
    md_content = f.read()

# Convert
html_content = md_to_html(md_content)

# Insert into template
final_html = TEMPLATE.replace('{CONTENT}', html_content)

# Write HTML
with open(HTML_FILE, 'w', encoding='utf-8') as f:
    f.write(final_html)

print(f"HTML generated: {HTML_FILE}")
print(f"Size: {len(final_html):,} bytes")
