-- pandoc filter for the design reports (tools/export_report.py)
--  * mode "html" (metadata link_mode): links to the sibling markdown documents point at their HTML pages
--    (README.md -> report.html, fem.md -> fem.html)
--  * mode "pdf": the documents are concatenated into one; links to them point at their first heading
--  * markdown images alone in a paragraph become figures whose caption is the alt text: the reports
--    describe their figures in the text, so the caption is dropped (the alt text stays)
local mode = "html"
local pages = { ["README.md"] = "report.html", ["fem.md"] = "fem.html", ["aeroelastic.md"] = "aeroelastic.html", ["propulsion.md"] = "propulsion.html",
                ["flight.md"] = "flight.html", ["service.md"] = "service.html", ["spars.md"] = "spars.html" }

function Meta(m)
  if m.link_mode then mode = pandoc.utils.stringify(m.link_mode) end
end

local function strip_captions(blocks)
  return blocks:walk({
    Figure = function(f)
      f.caption = pandoc.Caption({})
      return f
    end
  })
end

function Pandoc(doc)
  -- first level-1 heading of each source document, in order (README first, then fem)
  local h1 = {}
  doc.blocks:walk({ Header = function(h) if h.level == 1 then table.insert(h1, h.identifier) end end })
  -- the level-1 heading names its document ("# x: structural analysis (FEM)", "# x: aeroelastics and hinges", "# x: propulsion")
  local anchors = { ["README.md"] = h1[1] }
  for _, id in ipairs(h1) do
    if id:match("structural%-analysis") then anchors["fem.md"] = anchors["fem.md"] or id end
    if id:match("aeroelastics%-and%-hinges$") then anchors["aeroelastic.md"] = anchors["aeroelastic.md"] or id end
    if id:match("propulsion$") then anchors["propulsion.md"] = anchors["propulsion.md"] or id end
    if id:match("flight%-checks$") then anchors["flight.md"] = anchors["flight.md"] or id end
    if id:match("service%-loads$") then anchors["service.md"] = anchors["service.md"] or id end
    if id:match("spar%-sizing%-for%-flutter$") then anchors["spars.md"] = anchors["spars.md"] or id end
  end
  anchors["fem.md"] = anchors["fem.md"] or h1[2]
  doc.blocks = strip_captions(doc.blocks):walk({
    Link = function(l)
      local file, frag = l.target:match("^([^#/:]+%.md)(#?.*)$")
      if file and pages[file] then
        if mode == "pdf" then
          if frag ~= "" then l.target = frag elseif anchors[file] then l.target = "#" .. anchors[file] end
        else
          l.target = pages[file] .. frag
        end
      end
      return l
    end
  })
  return doc
end

return { { Meta = Meta }, { Pandoc = Pandoc } }
