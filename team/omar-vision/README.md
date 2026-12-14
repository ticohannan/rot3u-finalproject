# Checkers Bot
Install dependencies using Python 3.10.x

```
py -m venv env
env/Scripts/activate
pip install -r requirements.txt
```

In `main.py`, pass in the image you want to process. The image has some requirements:

1. It must have april tags of family `tag36h11` in the corners of the board.
2. The tags must be an equal distance x and y from each corner. 4cm x 4cm if you don't want to modify the code.
3. The tags must be id 0 (top right), 1 (top left), 2 (bottom right), 3 (bottom left) if you don't want to modify the code.