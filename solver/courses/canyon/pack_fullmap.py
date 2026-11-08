#!/usr/bin/env python3
"""Create compact display images for the combined Canyon route explorer.

Run after `routes full-bank`. Original scientific/map PNGs remain available.
"""
import json
from pathlib import Path
from PIL import Image


def main():
    path = Path(__file__).resolve().parent / 'runs/fullmap-explorer.html'
    html = path.read_text()
    begin = html.index('const DATA=') + len('const DATA=')
    end = html.index(',SETS=DATA.cohorts', begin)
    data = json.loads(html[begin:end])
    for cohort in data['cohorts']:
        for view in cohort['views']:
            original = Path(view.get('full_image', view['image'].replace('.preview.jpg', '.png')))
            target = original.with_suffix('.preview.jpg')
            image = Image.open(original).convert('RGB')
            image.thumbnail((1000, 1000), Image.Resampling.LANCZOS)
            image.save(target, quality=88, optimize=True)
            view.pop('full_image', None)
            view['full_file'] = original.name
            view['image'] = str(target)
    path.write_text(html[:begin] + json.dumps(data, separators=(',', ':')) + html[end:])
    print(path)


if __name__ == '__main__':
    main()
