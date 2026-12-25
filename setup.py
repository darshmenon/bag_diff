import re
from pathlib import Path

from setuptools import setup

# PyPI shows the README; relative links are made absolute so they work there
_url = 'https://github.com/darshmenon/bag_diff'
_readme = (Path(__file__).parent / 'README.md').read_text(encoding='utf-8')
_readme = re.sub(r'(!\[[^\]]*\]\()(?!https?:|#)', rf'\1{_url}/raw/main/', _readme)
_readme = re.sub(r'((?<!!)\[[^\]]*\]\()(?!https?:|#|mailto:)', rf'\1{_url}/blob/main/', _readme)

setup(long_description=_readme, long_description_content_type='text/markdown')
