"""Turn the frames saved with record_dir:=... into docs/demo.gif."""
import glob
import sys

from PIL import Image

src, out = sys.argv[1], sys.argv[2]
seconds = float(sys.argv[3]) if len(sys.argv) > 3 else 40.0
files = sorted(glob.glob(f'{src}/frame_*.png'))[:int(seconds * 10)]  # frames are saved at 10 fps


def shrink(path):
    im = Image.open(path).convert('RGB')
    return im.resize((im.width * 2 // 3, im.height * 2 // 3), Image.LANCZOS)


# One shared palette. The ball and robot are only a few pixels each, so add
# big swatches of their colours or the palette would drop them.
sample = shrink(files[0])
board = Image.new('RGB', (sample.width, sample.height * 2))
board.paste(sample, (0, 0))
board.paste((255, 130, 0), (0, sample.height, sample.width // 2, sample.height * 2))  # ball
board.paste((30, 80, 230), (sample.width // 2, sample.height, sample.width, sample.height * 2))
palette = board.quantize(colors=48, method=Image.MEDIANCUT)

frames = [shrink(f).quantize(palette=palette, dither=Image.NONE) for f in files[::2]]  # 2x speed
frames[0].save(out, save_all=True, append_images=frames[1:], duration=100, loop=0, optimize=True)
print(len(frames), 'frames ->', out)
