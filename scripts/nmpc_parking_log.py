"""Bounded asynchronous evidence; file I/O never owns a control-state lock."""

import csv
import json
import queue
import threading


class ParkingEvidence:
    """Preserve FIFO records and fail on overflow/write errors instead of dropping."""

    def __init__(self, folder, csv_name, json_name=None, capacity=4096):
        self.stream = (folder / csv_name).open('x', newline='')
        self.predictions = (folder / json_name).open('x') if json_name else None
        self.writer = None
        self.queue = queue.Queue(maxsize=capacity)
        self.error = None
        self.thread = threading.Thread(target=self.run, name='parking_evidence', daemon=True)
        self.thread.start()

    def check(self):
        """Surface evidence failure to the controller without waiting for storage."""
        if self.error:
            raise RuntimeError('PARKING_EVIDENCE_' + self.error)

    def record(self, row=None, prediction=None, message=None):
        """Queue a completed immutable record without doing serialization or I/O."""
        self.check()
        try:
            self.queue.put_nowait((row, prediction, message))
        except queue.Full as error:
            self.error = 'QUEUE_FULL'
            raise RuntimeError('PARKING_EVIDENCE_QUEUE_FULL') from error

    def write_item(self, item):
        """Write only on the evidence thread, outside all control locks."""
        row, prediction, message = item
        if row is not None:
            if self.writer is None:
                self.writer = csv.DictWriter(self.stream, fieldnames=list(row))
                self.writer.writeheader()
            self.writer.writerow(row)
            self.stream.flush()
        if prediction is not None:
            self.predictions.write(json.dumps(prediction, allow_nan=False) + '\n')
            self.predictions.flush()
        if message is not None:
            print(message, flush=True)

    def run(self):
        """Drain every accepted record and retain the first storage failure."""
        try:
            while True:
                item = self.queue.get()
                if item is None:
                    break
                self.write_item(item)
        except Exception as error:
            self.error = f'{type(error).__name__}: {error}'
        finally:
            self.stream.close()
            if self.predictions:
                self.predictions.close()

    def close(self):
        """Flush queued evidence after the controller has brake-held the vehicle."""
        if self.thread.is_alive():
            try:
                self.queue.put(None, timeout=1.0)
            except queue.Full as error:
                raise RuntimeError('Parking evidence close queue full') from error
            self.thread.join(timeout=10.0)
        if self.thread.is_alive():
            raise RuntimeError('Parking evidence writer did not finish')
        self.check()
