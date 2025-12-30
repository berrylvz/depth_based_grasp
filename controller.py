from dora import Node
import pyarrow as pa
import time

def main():
    node = Node()
    pa.array([])
    bottle_id = 0
    while True:
        print("Send bottle ID: ", bottle_id)
        node.send_output("bottle_id", pa.array([bottle_id]))
        # wait for not found or finish signal
        while True:
            event = node.next(0.1)
            if event and event["type"] == "INPUT":
                event_id = event["id"]
                if event_id == "bottle_not_found":
                    print("Bottle ID: ", bottle_id, " not found")
                elif event_id == "finish":
                    print("Grasp finished for bottle ID: ", bottle_id)
                bottle_id += 1
                if bottle_id > 5:
                    bottle_id = 0
                break


if __name__ == "__main__":
    main()
