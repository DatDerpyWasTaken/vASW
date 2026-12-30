import pygame
import pygame_gui

pygame.init()
window = pygame.display.set_mode((600, 400))
manager = pygame_gui.UIManager((600, 400))

# Example row
class ContactDefineRow:
    def __init__(self, y):
        self.sub_name_textbox = pygame_gui.elements.UITextEntryLine(
            relative_rect=pygame.Rect((50, y), (200, 30)),
            manager=manager
        )
        self.sub_lat_textbox = pygame_gui.elements.UITextEntryLine(
            relative_rect=pygame.Rect((300, y), (200, 30)),
            manager=manager
        )

row_array = [ContactDefineRow(50), ContactDefineRow(100)]

# Simulate JSON load
submarines = [
    {"name": "Alpha", "latitude": 51.5},
    {"name": "Bravo", "latitude": 52.0}
]

for i, sub_conf in enumerate(submarines):
    row = row_array[i]
    row.sub_name_textbox.set_text(sub_conf["name"])
    row.sub_lat_textbox.set_text(str(sub_conf["latitude"]))

clock = pygame.time.Clock()
running = True
while running:
    time_delta = clock.tick(60)/1000.0
    for event in pygame.event.get():
        if event.type == pygame.QUIT:
            running = False
        manager.process_events(event)
    manager.update(time_delta)
    window.fill((0, 0, 0))
    manager.draw_ui(window)
    pygame.display.update()