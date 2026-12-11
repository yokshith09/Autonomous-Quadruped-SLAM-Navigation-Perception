"""Supervisor Agent: System watchdog, Spatial Knowledge Graph custodian, and Episodic Memory manager."""
from typing import Optional, Dict, Any
from .base import BaseAgent
from .bus import MessageBus, MissionEventMsg, PoseMsg, GridMapMsg
from .knowledge_graph import SpatialKnowledgeGraph
from .episodic_memory import EpisodicMemory
from .spatial_memory import SpatialMemory

DOORWAY_MATCH_M = 0.6  # a doorway reported within this distance of a known one is the same doorway

class SupervisorAgent(BaseAgent):
    def __init__(self, bus: MessageBus, update_rate_hz: float = 2.0):
        super().__init__("SupervisorAgent", bus, update_rate_hz)
        self.knowledge_graph = SpatialKnowledgeGraph()
        self.episodic_memory = EpisodicMemory()
        self.announce_objects = True   # print each new detection (off on the LIMO: size-only blobs flood the log)
        self.places = SpatialMemory(bucket=1.0)  # doorways (and later objects) by position, metres
        self.latest_pose: Optional[PoseMsg] = None
        self.latest_grid: Optional[GridMapMsg] = None
        self.mission_status: str = "ACTIVE"

    def initialize(self) -> bool:
        self.bus.subscribe("mission/event", self.on_mission_event)
        self.bus.subscribe("pose/state", self.on_pose)
        self.bus.subscribe("map/grid", self.on_grid)
        self.is_running = True
        return True

    def on_pose(self, pose_msg: PoseMsg):
        self.latest_pose = pose_msg

    def on_grid(self, grid_msg: GridMapMsg):
        self.latest_grid = grid_msg

    def on_mission_event(self, event_msg: MissionEventMsg):
        rx = self.latest_pose.x if self.latest_pose else 0.0
        ry = self.latest_pose.y if self.latest_pose else 0.0
        
        # Log to episodic memory
        self.episodic_memory.record_event(
            timestamp=event_msg.timestamp,
            event_type=event_msg.event_type,
            description=f"{event_msg.event_type}: {event_msg.details}",
            coordinates={"x": rx, "y": ry},
            **event_msg.details
        )

        # Update knowledge graph
        if event_msg.event_type == "ROOM_ENTERED":
            room_id = event_msg.details.get("room_id", 1)
            room = self.knowledge_graph.get_or_create_room(room_id)
            room.status = "EXPLORING"
        elif event_msg.event_type == "ROOM_COMPLETED":
            room_id = event_msg.details.get("room_id", 1)
            room = self.knowledge_graph.get_or_create_room(room_id)
            room.status = "EXPLORED"
        elif event_msg.event_type == "OBJECT_DETECTED":
            e_id = event_msg.details.get("entity_id", "obj_1")
            cls_name = event_msg.details.get("class_name", "obstacle")
            pos = event_msg.details.get("position", (rx, ry, 0.4))
            room_id = event_msg.details.get("room_id", 1)
            is_new = e_id not in self.knowledge_graph.entities
            self.knowledge_graph.get_or_create_room(room_id)
            self.knowledge_graph.add_entity(e_id, cls_name, pos, room_id=room_id)
            if is_new and self.announce_objects and cls_name != "wall":
                print(f"  [SUPERVISOR] Detected new object: {e_id} at ({pos[0]:.2f}, {pos[1]:.2f}) in Room {room_id}")

    def step(self, current_time: float) -> None:
        if self.latest_grid:
            # Register newly discovered doorways, identified by place: the mapper's doorway list is re-ordered every
            # segmentation, so the list index named different doorways over time (17 entries for 10 doorways).
            rooms = self.latest_grid.doorway_rooms
            for idx, dw in enumerate(self.latest_grid.doorways):
                if self.places.any_near("doorway", dw[0], dw[1], DOORWAY_MATCH_M):
                    continue
                d_id = f"doorway_{len(self.knowledge_graph.doorways) + 1}"
                room_a, room_b = rooms[idx] if idx < len(rooms) else (0, 0)
                self.places.add("doorway", dw[0], dw[1], t=current_time, door_id=d_id)
                if d_id not in self.knowledge_graph.doorways:
                    self.knowledge_graph.add_doorway(d_id, dw, room_a, room_b)
                    self.episodic_memory.record_event(
                        timestamp=current_time,
                        event_type="DOORWAY_DETECTED",
                        description=f"Topological doorway bottleneck identified at ({dw[0]:.2f}, {dw[1]:.2f})",
                        coordinates={"x": dw[0], "y": dw[1]}
                    )

        if (current_time - getattr(self, 'last_log_time', 0.0)) > 3.0:
            self.last_log_time = current_time
            n_events = len(self.episodic_memory.events)
            n_rooms = len(self.knowledge_graph.rooms)
            print(f"  [SUPERVISOR] Knowledge Graph: {n_rooms} rooms | Episodic Timeline: {n_events} key events")

    def export_mission_report(self) -> Dict[str, Any]:
        return {
            "knowledge_graph": self.knowledge_graph.export_json(),
            "timeline_markdown": self.episodic_memory.generate_timeline_markdown()
        }
