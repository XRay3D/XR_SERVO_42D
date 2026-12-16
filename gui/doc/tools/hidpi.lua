-- Скриншоты сняты с плотностью 2x (make-screenshots.sh): ширина PNG на странице
-- = половина её пикселей, чтобы окна и диалоги были в натуральном размере, но чётче.
local function png_width(path)
  local f = io.open(path, "rb")
  if not f then return nil end
  local head = f:read(24)
  f:close()
  if not head or head:sub(2, 4) ~= "PNG" then return nil end
  local a, b, c, d = head:byte(17, 20)
  return ((a * 256 + b) * 256 + c) * 256 + d
end

function Image(img)
  if img.attributes.width then return nil end
  local w = png_width(img.src)
  if w then img.attributes.width = tostring(math.floor(w / 2)) .. "px" end
  return img
end
