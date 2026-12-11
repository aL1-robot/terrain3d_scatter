# Waterfall textures (tileable: shaped noise spectra, inverse FFT). x = across the fall, y = along it.
import numpy as np, sys
from PIL import Image
N = 512
rng = np.random.default_rng(7)
kx = np.fft.fftfreq(N) * N
ky = np.fft.fftfreq(N) * N
KX, KY = np.meshgrid(kx, ky)  # KY: rows (y), KX: columns (x)
def field(amp):
    ph = rng.uniform(0, 2 * np.pi, (N, N))
    f = np.real(np.fft.ifft2(amp * np.exp(1j * ph)))
    f = (f - f.mean()) / (f.std() + 1e-9)
    return f
def norm01(f, lo=2.0, hi=98.0):
    a, b = np.percentile(f, lo), np.percentile(f, hi)
    return np.clip((f - a) / (b - a), 0, 1)
ax = np.abs(KX) + 1e-6
ay = np.abs(KY)
# streaks: fine across (x), long along (y)
streak = field(np.where((ax >= 6) & (ax <= 120), ax ** -0.5, 0) * np.exp(-(ay / 2.5) ** 2))
# strands: wide and long
strand = field(np.where((ax >= 1) & (ax <= 14), ax ** -0.8, 0) * np.exp(-(ay / 1.5) ** 2))
# clumps: small blobs, a little drawn out along y
kr = np.sqrt((KX) ** 2 + (KY * 2.5) ** 2) + 1e-6
clump = field(np.where((kr >= 18) & (kr <= 90), kr ** -0.7, 0))
# foam: bubbly cells (ridged band-limited noise, two octaves)
kr2 = np.sqrt(KX ** 2 + KY ** 2) + 1e-6
f1 = field(np.where((kr2 >= 10) & (kr2 <= 28), 1.0, 0))
f2 = field(np.where((kr2 >= 30) & (kr2 <= 70), 1.0, 0))
foam = 0.65 * (1 - np.abs(f1) / 2.2) + 0.35 * (1 - np.abs(f2) / 2.2)
img = np.stack([norm01(streak), norm01(clump), norm01(strand), norm01(foam)], axis=-1)
Image.fromarray((img * 255 + 0.5).astype(np.uint8), 'RGBA').save(sys.argv[1])
print('saved', sys.argv[1])
